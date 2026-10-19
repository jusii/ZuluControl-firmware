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

#include <cstdint>
#include <string>

#include "zc_controller.h"

void zc_http_start(zc::Controller* controller, void (*restart)(uint32_t delay_ms), std::string (*health)());
