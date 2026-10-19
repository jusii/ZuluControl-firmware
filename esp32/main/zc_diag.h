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

// Diagnosis without a serial cable: everything the board logs goes to the
// console and to two buffers that /log serves, the first 8 KB since boot
// and the latest 16 KB. Nothing secret is logged: the controller never logs
// the WiFi credentials, and the WiFi driver's own log, which names the
// network, is limited to warnings.

#pragma once

#include <cstdarg>
#include <string>

// Hooks the ESP-IDF log output; call first thing at boot.
void zc_diag_init();
// A line from the controller (no timestamp of its own)
void zc_diag_vlog(const char* format, va_list args);
std::string zc_diag_log_text();
