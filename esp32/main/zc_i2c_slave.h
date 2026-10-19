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

#pragma once

#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "zc_link.h"

// Starts the slave on I2C port 0. Call it from the task whose core should
// take the interrupt.
esp_err_t zc_i2c_slave_start(zc::SlaveLink* link, int sda, int scl, uint16_t address);
// The task that gets a notification per complete message
void zc_i2c_slave_set_notify(TaskHandle_t notify);
