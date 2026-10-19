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

#include "zc_diag.h"

#include <cstdio>
#include <cstring>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"

#define BOOT_LOG_SIZE 8192
#define RING_LOG_SIZE 16384

static char s_boot[BOOT_LOG_SIZE];
static size_t s_boot_length = 0;
static char s_ring[RING_LOG_SIZE];
static size_t s_ring_head = 0;   // Next write position
static bool s_ring_wrapped = false;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static vprintf_like_t s_console = nullptr;

static void append(const char* text, size_t length) {
   portENTER_CRITICAL(&s_mux);
   size_t boot_room = BOOT_LOG_SIZE - s_boot_length;
   size_t boot_take = length < boot_room ? length : boot_room;
   memcpy(s_boot + s_boot_length, text, boot_take);
   s_boot_length += boot_take;
   for (size_t i = 0; i < length; i++) {
      s_ring[s_ring_head++] = text[i];
      if (s_ring_head == RING_LOG_SIZE) {
         s_ring_head = 0;
         s_ring_wrapped = true;
      }
   }
   portEXIT_CRITICAL(&s_mux);
}

static int log_vprintf(const char* format, va_list args) {
   char line[256];
   va_list copy;
   va_copy(copy, args);
   int n = vsnprintf(line, sizeof(line), format, copy);
   va_end(copy);
   if (n > 0) append(line, (size_t)n < sizeof(line) ? (size_t)n : sizeof(line) - 1);
   return s_console ? s_console(format, args) : n;
}

void zc_diag_init() {
   s_console = esp_log_set_vprintf(log_vprintf);
   // The WiFi driver logs the network name when it connects
   esp_log_level_set("wifi", ESP_LOG_WARN);
   esp_log_level_set("wifi_init", ESP_LOG_WARN);
}

void zc_diag_vlog(const char* format, va_list args) {
   char line[256];
   int prefix = snprintf(line, sizeof(line), "Z (%lu) ", (unsigned long)(esp_timer_get_time() / 1000));
   int n = vsnprintf(line + prefix, sizeof(line) - prefix, format, args);
   if (n < 0) return;
   size_t length = prefix + ((size_t)n < sizeof(line) - prefix ? (size_t)n : sizeof(line) - prefix - 1);
   append(line, length);
   fwrite(line, 1, length, stdout);
}

std::string zc_diag_log_text() {
   std::string text;
   text.reserve(BOOT_LOG_SIZE + RING_LOG_SIZE + 64);
   text += "=== boot ===\n";
   portENTER_CRITICAL(&s_mux);
   text.append(s_boot, s_boot_length);
   if (s_boot_length == BOOT_LOG_SIZE) text += "\n[boot log full]";
   text += "\n=== latest ===\n";
   if (s_ring_wrapped) text.append(s_ring + s_ring_head, RING_LOG_SIZE - s_ring_head);
   text.append(s_ring, s_ring_head);
   portEXIT_CRITICAL(&s_mux);
   return text;
}
