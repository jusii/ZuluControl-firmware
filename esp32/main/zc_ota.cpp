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

#include "zc_ota.h"

#include <atomic>

#include "esp_log.h"
#include "esp_ota_ops.h"

static const char* TAG = "zc_ota";

static std::atomic<bool> s_busy{false};

class OtaSink : public zc::FirmwareSink {
public:
   explicit OtaSink(const char* name) : name_(name) {}

   bool Begin() override {
      bool expected = false;
      if (!s_busy.compare_exchange_strong(expected, true)) {
         ESP_LOGW(TAG, "%s update refused: another update is running", name_);
         return false;
      }
      partition_ = esp_ota_get_next_update_partition(nullptr);
      if (partition_ == nullptr) {
         ESP_LOGE(TAG, "no OTA partition to write");
         s_busy = false;
         return false;
      }
      // Erases as it goes, so no flash operation holds the system for long
      esp_err_t err = esp_ota_begin(partition_, OTA_WITH_SEQUENTIAL_WRITES, &handle_);
      if (err != ESP_OK) {
         ESP_LOGE(TAG, "esp_ota_begin: %s", esp_err_to_name(err));
         s_busy = false;
         return false;
      }
      open_ = true;
      ESP_LOGI(TAG, "%s update into %s at 0x%08lx", name_, partition_->label, (unsigned long)partition_->address);
      return true;
   }

   bool Write(const uint8_t* data, size_t length) override {
      if (!open_) return false;
      esp_err_t err = esp_ota_write(handle_, data, length);
      if (err != ESP_OK) {
         ESP_LOGE(TAG, "esp_ota_write: %s", esp_err_to_name(err));
         return false;
      }
      return true;
   }

   bool Finish() override {
      if (!open_) return false;
      open_ = false;
      // Checks the image header, the segments and the appended SHA-256
      esp_err_t err = esp_ota_end(handle_);
      if (err == ESP_OK) err = esp_ota_set_boot_partition(partition_);
      s_busy = false;
      if (err != ESP_OK) {
         ESP_LOGE(TAG, "%s update rejected: %s", name_, esp_err_to_name(err));
         return false;
      }
      ESP_LOGI(TAG, "%s update verified; %s boots next, on probation", name_, partition_->label);
      return true;
   }

   void Abort() override {
      if (!open_) return;
      open_ = false;
      esp_ota_abort(handle_);
      s_busy = false;
      ESP_LOGW(TAG, "%s update aborted", name_);
   }

private:
   const char* name_;
   const esp_partition_t* partition_ = nullptr;
   esp_ota_handle_t handle_ = 0;
   bool open_ = false;
};

static OtaSink s_http_sink("HTTP");
static OtaSink s_i2c_sink("I2C");

zc::FirmwareSink* zc_ota_http_sink() { return &s_http_sink; }
zc::FirmwareSink* zc_ota_i2c_sink() { return &s_i2c_sink; }

void zc_ota_report() {
   const esp_partition_t* running = esp_ota_get_running_partition();
   esp_ota_img_states_t state;
   if (running && esp_ota_get_state_partition(running, &state) == ESP_OK) {
      ESP_LOGI(TAG, "running %s%s", running->label,
               state == ESP_OTA_IMG_PENDING_VERIFY ? ", new image awaiting confirmation" : "");
   } else if (running) {
      ESP_LOGI(TAG, "running %s", running->label);
   }
}

void zc_ota_mark_valid() {
   const esp_partition_t* running = esp_ota_get_running_partition();
   esp_ota_img_states_t state;
   if (running && esp_ota_get_state_partition(running, &state) == ESP_OK && state == ESP_OTA_IMG_PENDING_VERIFY) {
      if (esp_ota_mark_app_valid_cancel_rollback() == ESP_OK) {
         ESP_LOGI(TAG, "image in %s confirmed", running->label);
      }
   }
}
