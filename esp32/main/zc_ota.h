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

#include "zc_fwimage.h"

// Sinks that write the inactive OTA slot. Only one update runs at a time:
// Begin() on either fails while the other is open.
zc::FirmwareSink* zc_ota_http_sink();
zc::FirmwareSink* zc_ota_i2c_sink();

// Logs the running slot and whether it still awaits confirmation
void zc_ota_report();
// Confirms the running image, cancelling the bootloader's rollback
void zc_ota_mark_valid();
