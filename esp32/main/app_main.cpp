/**
 * ZuluControl-firmware ESP32 port
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * https://www.gnu.org/licenses/gpl-3.0.html
 **/

// ZuluControl on a Seeed XIAO ESP32-S3, XIAO ESP32-C3 or ESP32-C3 SuperMini.

#include <atomic>
#include <cstdio>
#include <cstring>
#include <string>

#include "driver/gpio.h"
#include "esp_app_desc.h"
#include "esp_event.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "zc_controller.h"
#include "zc_diag.h"
#include "zc_http.h"
#include "zc_i2c_slave.h"
#include "zc_ota.h"

#ifndef FW_GITHASH
#define FW_GITHASH ""
#endif
#define FW_VERSION __DATE__ " " FW_GITHASH

static const char* TAG = "zc";

#if CONFIG_ZC_ESP32C3_SUPERMINI
static const int I2C_SLAVE_SDA_PIN = 3;
static const int I2C_SLAVE_SCL_PIN = 4;
#elif CONFIG_IDF_TARGET_ESP32C3
static const int I2C_SLAVE_SDA_PIN = 9;   // D9, also the BOOT strapping pin
static const int I2C_SLAVE_SCL_PIN = 10;  // D10
#else
static const int I2C_SLAVE_SDA_PIN = 8;   // D9
static const int I2C_SLAVE_SCL_PIN = 9;   // D10
static const gpio_num_t GPIO_USER_LED = GPIO_NUM_21;  // Active low
#endif
static const uint16_t I2C_SLAVE_ADDRESS = 0x45;

#define WIFI_CONNECTED_BIT BIT0
#define WIFI_GOT_IP_BIT BIT1
#define WIFI_DISCONNECTED_BIT BIT2
static constexpr uint32_t DHCP_TIMEOUT_MS = 15000;

static zc::SlaveLink s_link;
static zc::Controller* s_controller = nullptr;
static EventGroupHandle_t s_wifi_events = nullptr;
static esp_netif_t* s_netif = nullptr;
#if !CONFIG_FREERTOS_UNICORE
static SemaphoreHandle_t s_i2c_ready = nullptr;
#endif
static std::atomic<int> s_disconnect_reason{0};  // Last STA_DISCONNECTED reason
static std::atomic<bool> s_wifi_busy{false};      // Connecting or associated

// The common disconnect reasons, as a hint for the server log
static const char* reason_hint(int reason) {
   switch (reason) {
      case 0: return "no answer";
      case WIFI_REASON_AUTH_EXPIRE: return "authentication timed out";
      case WIFI_REASON_ASSOC_EXPIRE: return "association expired";
      case WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT: return "handshake timeout, check the password";
      case WIFI_REASON_HANDSHAKE_TIMEOUT: return "handshake timeout, check the password";
      case WIFI_REASON_BEACON_TIMEOUT: return "beacon timeout, weak signal";
      case WIFI_REASON_NO_AP_FOUND: return "network not found";
      case WIFI_REASON_AUTH_FAIL: return "authentication failed, check the password";
      case WIFI_REASON_ASSOC_FAIL: return "association failed";
      case WIFI_REASON_CONNECTION_FAIL: return "connection failed";
      case WIFI_REASON_NO_AP_FOUND_W_COMPATIBLE_SECURITY: return "network found, security not supported";
      case WIFI_REASON_NO_AP_FOUND_IN_AUTHMODE_THRESHOLD: return "network found, security below WPA2";
      case WIFI_REASON_NO_AP_FOUND_IN_RSSI_THRESHOLD: return "network found, signal too weak";
      default: return "see the reason code";
   }
}

// ── Platform ────────────────────────────────────────────────────────────────

static void restart_after(uint32_t delay_ms) {
   ESP_LOGI(TAG, "restarting in %u ms", (unsigned)delay_ms);
   vTaskDelay(pdMS_TO_TICKS(delay_ms));
   esp_restart();
}

class EspPlatform : public zc::ControllerPlatform {
public:
   uint32_t Millis() override { return (uint32_t)(esp_timer_get_time() / 1000); }
   void SleepMs(uint32_t ms) override { vTaskDelay(pdMS_TO_TICKS(ms ? ms : 1)); }
   void VLog(const char* format, va_list args) override { zc_diag_vlog(format, args); }

   bool WifiConnect(const std::string& ssid, const std::string* pass, const zc::StaticIp& staticIp,
                    uint32_t timeoutMs, char* ipOut, size_t ipOutLength) override {
      bool same = ssid == ssid_ && (pass ? std::string(*pass) : std::string()) == pass_ &&
                  (pass != nullptr) == secured_ && staticIp.set == staticIp_.set &&
                  (!staticIp.set || (staticIp.ip == staticIp_.ip && staticIp.netmask == staticIp_.netmask &&
                                     staticIp.gateway == staticIp_.gateway));
      if (same && WifiLinkUp()) {
         // A handshake restart (the server rebooted) keeps the association
         CurrentIp(ipOut, ipOutLength);
         ESP_LOGI(TAG, "already on the requested network");
         return true;
      }

      ssid_ = ssid;
      pass_ = pass ? *pass : std::string();
      secured_ = pass != nullptr;
      staticIp_ = staticIp;

      StopWifi();
      xEventGroupClearBits(s_wifi_events, WIFI_CONNECTED_BIT | WIFI_GOT_IP_BIT | WIFI_DISCONNECTED_BIT);

      wifi_config_t config = {};
      strncpy((char*)config.sta.ssid, ssid.c_str(), sizeof(config.sta.ssid));
      if (pass) strncpy((char*)config.sta.password, pass->c_str(), sizeof(config.sta.password));
      config.sta.threshold.authmode = pass ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;
      config.sta.sae_pwe_h2e = WPA3_SAE_PWE_BOTH;
      esp_err_t err = esp_wifi_set_config(WIFI_IF_STA, &config);
      memset(&config, 0, sizeof(config));
      if (err != ESP_OK) return WifiApiFailed("esp_wifi_set_config", err);

      if (staticIp.set) {
         esp_netif_dhcpc_stop(s_netif);
         esp_netif_ip_info_t info = {};
         info.ip.addr = staticIp.ip;
         info.netmask.addr = staticIp.netmask;
         info.gw.addr = staticIp.gateway;
         esp_netif_set_ip_info(s_netif, &info);
      } else {
         esp_netif_dhcpc_start(s_netif);  // Already running is fine
      }

      const uint32_t start = Millis();
      s_disconnect_reason = 0;
      bool associated = false;
      // Give association retries their own budget before waiting for DHCP.
      for (uint32_t elapsed = 0; elapsed < timeoutMs; elapsed = Millis() - start) {
         xEventGroupClearBits(s_wifi_events, WIFI_DISCONNECTED_BIT);
         s_wifi_busy = true;
         err = esp_wifi_connect();
         if (err != ESP_OK) {
            s_wifi_busy = false;
            return WifiApiFailed("esp_wifi_connect", err);
         }
         EventBits_t bits = xEventGroupWaitBits(s_wifi_events, WIFI_CONNECTED_BIT | WIFI_DISCONNECTED_BIT,
                                               pdFALSE, pdFALSE, pdMS_TO_TICKS(timeoutMs - elapsed));
         if (bits & WIFI_CONNECTED_BIT) {
            associated = true;
            break;
         }
         if (!(bits & WIFI_DISCONNECTED_BIT)) break;
         vTaskDelay(pdMS_TO_TICKS(200));
      }

      EventBits_t dhcpResult = 0;
      if (associated && !staticIp.set) {
         dhcpResult = xEventGroupWaitBits(s_wifi_events, WIFI_GOT_IP_BIT | WIFI_DISCONNECTED_BIT,
                                         pdFALSE, pdFALSE, pdMS_TO_TICKS(DHCP_TIMEOUT_MS));
      }
      if (associated && (staticIp.set || (dhcpResult & WIFI_GOT_IP_BIT))) {
         CurrentIp(ipOut, ipOutLength);
         return true;
      }
      // An explicit disconnect can overwrite the failure reported by the driver.
      const int reason = s_disconnect_reason;
      const bool dhcpTimedOut = associated && !(dhcpResult & WIFI_DISCONNECTED_BIT);
      StopWifi();
      failure_ = DescribeFailure(ssid, reason, dhcpTimedOut);
      ESP_LOGW(TAG, "WiFi connect failed: %s", failure_.c_str());
      return false;
   }

   std::string WifiFailureDetail() override { return failure_; }

   void WifiDisconnect() override {
      StopWifi();
      ssid_.clear();
      pass_.clear();
   }

   bool WifiLinkUp() override {
      EventBits_t bits = xEventGroupGetBits(s_wifi_events);
      return staticIp_.set ? (bits & WIFI_CONNECTED_BIT) : (bits & WIFI_GOT_IP_BIT);
   }

   void HttpStart() override { zc_http_start(s_controller, &restart_after, &HealthJson); }

   void SetLed(bool on) override {
#if !CONFIG_IDF_TARGET_ESP32C3
      gpio_set_level(GPIO_USER_LED, on ? 0 : 1);
#endif
   }

   void MarkFirmwareGood() override { zc_ota_mark_valid(); }

   void Restart(uint32_t delayMs) override { restart_after(delayMs); }

   zc::FirmwareSink* Firmware() override { return zc_ota_i2c_sink(); }

   static std::string HealthJson();

private:
   bool WifiApiFailed(const char* api, esp_err_t error) {
      failure_ = std::string(api) + ": " + esp_err_to_name(error);
      ESP_LOGW(TAG, "%s", failure_.c_str());
      return false;
   }

   // Ends a connect in progress and waits for its disconnect event, so the
   // next set_config/connect does not find the driver still connecting.
   void StopWifi() {
      if (!s_wifi_busy) return;
      xEventGroupClearBits(s_wifi_events, WIFI_DISCONNECTED_BIT);
      if (esp_wifi_disconnect() == ESP_OK) {
         xEventGroupWaitBits(s_wifi_events, WIFI_DISCONNECTED_BIT, pdTRUE, pdFALSE, pdMS_TO_TICKS(1000));
      }
      s_wifi_busy = false;
   }

   // The disconnect reason and what a scan hears; network names stay out
   std::string DescribeFailure(const std::string& ssid, int reason, bool dhcpTimedOut) {
      char seen[96] = "scan failed";
      wifi_scan_config_t scan = {};
      scan.show_hidden = true;
      if (esp_wifi_scan_start(&scan, true) == ESP_OK) {
         uint16_t count = 32;
         static wifi_ap_record_t records[32];
         if (esp_wifi_scan_get_ap_records(&count, records) == ESP_OK) {
            int best = -127, found = -1;
            for (uint16_t i = 0; i < count; i++) {
               if (records[i].rssi > best) best = records[i].rssi;
               if (found < 0 && ssid == (const char*)records[i].ssid) found = i;
            }
            if (found >= 0) {
               snprintf(seen, sizeof(seen), "network seen at %d dBm on channel %d", records[found].rssi,
                        records[found].primary);
            } else if (count == 0) {
               snprintf(seen, sizeof(seen), "no networks heard at all, check the antenna");
            } else {
               snprintf(seen, sizeof(seen), "network not seen (%u networks heard, strongest %d dBm)",
                        (unsigned)count, best);
            }
         }
      }
      char text[192];
      if (dhcpTimedOut) {
         snprintf(text, sizeof(text), "associated but DHCP timed out; %s", seen);
      } else {
         snprintf(text, sizeof(text), "reason %d (%s); %s", reason, reason_hint(reason), seen);
      }
      return text;
   }

   void CurrentIp(char* out, size_t length) {
      esp_netif_ip_info_t info = {};
      esp_netif_get_ip_info(s_netif, &info);
      snprintf(out, length, IPSTR, IP2STR(&info.ip));
   }

   std::string ssid_;
   std::string pass_;
   bool secured_ = false;
   zc::StaticIp staticIp_;
   std::string failure_;
};

static EspPlatform s_platform;

// ── /health ─────────────────────────────────────────────────────────────────

static const char* reset_reason_name(esp_reset_reason_t reason) {
   switch (reason) {
      case ESP_RST_POWERON: return "poweron";
      case ESP_RST_EXT: return "external";
      case ESP_RST_SW: return "software";
      case ESP_RST_PANIC: return "panic";
      case ESP_RST_INT_WDT: return "interrupt_watchdog";
      case ESP_RST_TASK_WDT: return "task_watchdog";
      case ESP_RST_WDT: return "watchdog";
      case ESP_RST_DEEPSLEEP: return "deepsleep";
      case ESP_RST_BROWNOUT: return "brownout";
      case ESP_RST_SDIO: return "sdio";
      case ESP_RST_USB: return "usb";
      case ESP_RST_JTAG: return "jtag";
      default: return "unknown";
   }
}

static const char* ota_state_name(const esp_partition_t* partition) {
   esp_ota_img_states_t state;
   if (partition == nullptr || esp_ota_get_state_partition(partition, &state) != ESP_OK) return "undefined";
   switch (state) {
      case ESP_OTA_IMG_NEW: return "new";
      case ESP_OTA_IMG_PENDING_VERIFY: return "pending_verify";
      case ESP_OTA_IMG_VALID: return "valid";
      case ESP_OTA_IMG_INVALID: return "invalid";
      case ESP_OTA_IMG_ABORTED: return "aborted";
      default: return "undefined";
   }
}

static void hex(const uint8_t* data, size_t length, char* out) {
   for (size_t i = 0; i < length; i++) sprintf(out + 2 * i, "%02x", data[i]);
   out[2 * length] = 0;
}

std::string EspPlatform::HealthJson() {
   // The image digest: the SHA-256 appended to the .bin, i.e. its last 32 bytes
   static char image_sha[65] = {0};
   const esp_partition_t* running = esp_ota_get_running_partition();
   if (image_sha[0] == 0 && running) {
      uint8_t sha[32];
      if (esp_partition_get_sha256(running, sha) == ESP_OK) hex(sha, sizeof(sha), image_sha);
   }
   char elf_sha[65] = {0};
   hex(esp_app_get_description()->app_elf_sha256, 32, elf_sha);

   wifi_ap_record_t ap = {};
   bool link = s_platform.WifiLinkUp();
   char rssi[8] = "null";
   if (link && esp_wifi_sta_get_ap_info(&ap) == ESP_OK) snprintf(rssi, sizeof(rssi), "%d", ap.rssi);

   zc::LinkStats stats = s_link.Stats();
   char buffer[1024];
   snprintf(buffer, sizeof(buffer),
            "{\"uptimeMs\": %llu, \"resetReason\": \"%s\", \"freeHeap\": %u, \"minFreeHeap\": %u, "
            "\"wifiLinkUp\": %s, \"rssi\": %s, "
            "\"firmware\": {\"version\": \"%s\", \"slot\": \"%s\", \"otaState\": \"%s\", "
            "\"imageSha256\": \"%s\", \"elfSha256\": \"%s\"}, "
            "%s, "
            "\"i2c\": {\"messagesReceived\": %lu, \"messagesDropped\": %lu, \"messagesOversize\": %lu, "
            "\"messagesAbandoned\": %lu, \"packetsSent\": %lu, \"noopsSent\": %lu, \"payloadsTruncated\": %lu}}",
            (unsigned long long)(esp_timer_get_time() / 1000), reset_reason_name(esp_reset_reason()),
            (unsigned)esp_get_free_heap_size(), (unsigned)esp_get_minimum_free_heap_size(),
            link ? "true" : "false", rssi, FW_VERSION, running ? running->label : "?", ota_state_name(running),
            image_sha, elf_sha, s_controller->HealthFields().c_str(),
            (unsigned long)stats.messagesReceived, (unsigned long)stats.messagesDropped,
            (unsigned long)stats.messagesOversize, (unsigned long)stats.messagesAbandoned,
            (unsigned long)stats.packetsSent, (unsigned long)stats.noopsSent,
            (unsigned long)stats.payloadsTruncated);
   return buffer;
}

// ── WiFi ────────────────────────────────────────────────────────────────────

static void wifi_event(void*, esp_event_base_t base, int32_t id, void* data) {
   if (base == WIFI_EVENT && id == WIFI_EVENT_STA_CONNECTED) {
      xEventGroupSetBits(s_wifi_events, WIFI_CONNECTED_BIT);
   } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
      const wifi_event_sta_disconnected_t* event = (const wifi_event_sta_disconnected_t*)data;
      s_disconnect_reason = event->reason;
      s_wifi_busy = false;
      xEventGroupClearBits(s_wifi_events, WIFI_CONNECTED_BIT | WIFI_GOT_IP_BIT);
      xEventGroupSetBits(s_wifi_events, WIFI_DISCONNECTED_BIT);
   } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
      xEventGroupSetBits(s_wifi_events, WIFI_GOT_IP_BIT);
   } else if (base == IP_EVENT && id == IP_EVENT_STA_LOST_IP) {
      xEventGroupClearBits(s_wifi_events, WIFI_GOT_IP_BIT);
   }
}

static void wifi_init() {
   esp_err_t err = nvs_flash_init();  // PHY calibration data only; no credentials are stored
   if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
      nvs_flash_erase();
      nvs_flash_init();
   }
   ESP_ERROR_CHECK(esp_netif_init());
   ESP_ERROR_CHECK(esp_event_loop_create_default());
   s_netif = esp_netif_create_default_wifi_sta();
   esp_netif_set_hostname(s_netif, CONFIG_LWIP_LOCAL_HOSTNAME);  // Sent in the DHCP request
   s_wifi_events = xEventGroupCreate();

   wifi_init_config_t config = WIFI_INIT_CONFIG_DEFAULT();
   ESP_ERROR_CHECK(esp_wifi_init(&config));
   // The credentials come from the server at every boot and stay in RAM
   ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
   ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event, nullptr));
   ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, ESP_EVENT_ANY_ID, &wifi_event, nullptr));
   ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
   ESP_ERROR_CHECK(esp_wifi_start());
#if !CONFIG_ZC_WIFI_POWER_SAVE
   esp_wifi_set_ps(WIFI_PS_NONE);  // As the Pico build: no power save, prompt replies
#endif
}

// ── Tasks ───────────────────────────────────────────────────────────────────

static void i2c_init() {
   esp_err_t err = zc_i2c_slave_start(&s_link, I2C_SLAVE_SDA_PIN, I2C_SLAVE_SCL_PIN, I2C_SLAVE_ADDRESS);
   if (err != ESP_OK) ESP_LOGE(TAG, "I2C slave did not start");
}

#if !CONFIG_FREERTOS_UNICORE
static void i2c_init_task(void*) {
   // The interrupt is taken on the core that installs it
   i2c_init();
   xSemaphoreGive(s_i2c_ready);
   vTaskDelete(nullptr);
}
#endif

static void controller_task(void*) {
   s_controller->Start();
   while (true) {
      s_controller->Loop();
      ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(2));
   }
}

extern "C" void app_main(void) {
   zc_diag_init();

   // The server probes for this board early in its boot: the slave starts first
#if CONFIG_FREERTOS_UNICORE
   i2c_init();
#else
   s_i2c_ready = xSemaphoreCreateBinary();
   xTaskCreatePinnedToCore(i2c_init_task, "zc_i2c_init", 4096, nullptr, 20, nullptr, 1);
   xSemaphoreTake(s_i2c_ready, portMAX_DELAY);
#endif

   ESP_LOGI(TAG, "ZuluControl %s, I2C API %s", FW_VERSION, I2C_API_VERSION);
   zc_ota_report();

#if !CONFIG_IDF_TARGET_ESP32C3
   gpio_config_t led = {};
   led.pin_bit_mask = 1ULL << GPIO_USER_LED;
   led.mode = GPIO_MODE_OUTPUT;
   gpio_config(&led);
   gpio_set_level(GPIO_USER_LED, 1);
#endif

   wifi_init();

   s_controller = new zc::Controller(s_link, s_platform, FW_VERSION);
   TaskHandle_t task = nullptr;
   xTaskCreatePinnedToCore(controller_task, "zc_ctrl", 8192, nullptr, 5, &task, 0);
   zc_i2c_slave_set_notify(task);
}
