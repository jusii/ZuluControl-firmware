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

// I2C slave glue. The ESP-IDF slave driver (version 2) sets the controller
// up, collects what the master writes and holds SCL low when the master
// addresses a read. The reply is written straight to the TX FIFO from the
// request callback, in the interrupt, so it never waits for a task and is
// not delayed by flash writes (the handler and the link live in IRAM).

#include "zc_i2c_slave.h"

#include "driver/i2c_slave.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "hal/i2c_ll.h"
#include "soc/soc_caps.h"

static const char* TAG = "zc_i2c";

static zc::SlaveLink* s_link = nullptr;
static i2c_slave_dev_handle_t s_handle = nullptr;
static TaskHandle_t s_notify_task = nullptr;
static i2c_dev_t* s_hw = nullptr;

static IRAM_ATTR bool on_receive(i2c_slave_dev_handle_t, const i2c_slave_rx_done_event_data_t* evt, void*) {
   s_link->OnReceive(evt->buffer, evt->length);
   return false;
}

static IRAM_ATTR bool on_request(i2c_slave_dev_handle_t, const i2c_slave_request_event_data_t*, void*) {
   // Bytes the master did not read stay in the FIFO on this chip (the Pico
   // drops them); they must not lead the next reply.
   uint32_t room = 0;
   i2c_ll_get_txfifo_len(s_hw, &room);
   if (room != SOC_I2C_FIFO_LEN) i2c_ll_txfifo_rst(s_hw);

   uint8_t reply[BUFFER_LENGTH];
   size_t n = s_link->OnRequest(reply);
   i2c_ll_write_txfifo(s_hw, reply, (uint8_t)n);
   i2c_ll_slave_clear_stretch(s_hw);
   return false;
}

static IRAM_ATTR void on_message(void*) {
   if (s_notify_task == nullptr) return;
   BaseType_t woken = pdFALSE;
   vTaskNotifyGiveFromISR(s_notify_task, &woken);
   if (woken) portYIELD_FROM_ISR();
}

void zc_i2c_slave_set_notify(TaskHandle_t notify) {
   s_notify_task = notify;
}

esp_err_t zc_i2c_slave_start(zc::SlaveLink* link, int sda, int scl, uint16_t address) {
   s_link = link;
   s_link->Init(&on_message, nullptr);

   i2c_slave_config_t config = {};
   config.i2c_port = I2C_NUM_0;  // I2C_NUM_1 stays free for a display bus
   config.sda_io_num = (gpio_num_t)sda;
   config.scl_io_num = (gpio_num_t)scl;
   config.clk_source = I2C_CLK_SRC_DEFAULT;
   config.send_buf_depth = 64;       // Unused: replies bypass the driver's ringbuffer
   config.receive_buf_depth = 4096;  // A firmware chunk is 3 + 2048 bytes in one write
   config.slave_addr = address;
   config.addr_bit_len = I2C_ADDR_BIT_LEN_7;
   config.intr_priority = 0;
   config.flags.enable_internal_pullup = 1;

   esp_err_t err = i2c_new_slave_device(&config, &s_handle);
   if (err != ESP_OK) {
      ESP_LOGE(TAG, "slave init failed: %s", esp_err_to_name(err));
      return err;
   }
   s_hw = I2C_LL_GET_HW(I2C_NUM_0);

   i2c_slave_event_callbacks_t callbacks = {};
   callbacks.on_request = on_request;
   callbacks.on_receive = on_receive;
   err = i2c_slave_register_event_callbacks(s_handle, &callbacks, nullptr);
   if (err != ESP_OK) {
      ESP_LOGE(TAG, "callback registration failed: %s", esp_err_to_name(err));
      return err;
   }
   ESP_LOGI(TAG, "slave at 0x%02X on SDA %d / SCL %d, core %d", address, sda, scl, xPortGetCoreID());
   return ESP_OK;
}
