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

// I2C protocol constants. These mirror src/ZuluControlI2CClient.h of the
// Pico build, which cannot be included here because it pulls in the pico-sdk.
//
// Packet format, both directions: [command][length_hi][length_lo][payload].
// The ZuluSCSI/ZuluIDE is the master; this board is the slave at 0x45.

#pragma once

#define I2C_API_VERSION "5.0.0"

#define MAX_MSG_SIZE 2048               // Largest payload the server sends (firmware chunks)
#define MAX_CLIENT_MSG_SIZE 512         // Largest payload the server accepts (WEBUI_MAX_MSG_SIZE)
#define FILENAMES_JSON_CACHE_SIZE 51200
#define BUFFER_LENGTH 8                 // Payload bytes per master read
#define INPUT_BUFFER_COUNT 20
#define OUTPUT_BUFFER_COUNT 24

#define I2C_SERVER_API_VERSION  0x1
#define I2C_SERVER_WIFI_CONNECT 0x2
#define I2C_SERVER_UPDATE_FW_REQUEST 0x3   // Server requests the client to start, stop, or abort a firmware upgrade
#define I2C_SERVER_UPDATE_FW_DATA 0x4      // Server sends a chunk of firmware data to the client
#define I2C_SERVER_UPDATE_FILENAME_CACHE 0x8
#define I2C_SERVER_IMAGE_FILENAME 0x9
#define I2C_SERVER_SYSTEM_STATUS_JSON 0xA
#define I2C_SERVER_IMAGE_JSON 0xB
#define I2C_SERVER_SSID 0xD
#define I2C_SERVER_SSID_PASS 0xE
#define I2C_SERVER_RESET 0xF
#define I2C_SERVER_STATIC_IP 0x10
#define I2C_SERVER_IP_ADDRESS_ACK 0x11
#define I2C_SERVER_DEVICE_LIST_JSON 0x12   // ZuluSCSI: JSON array of removable device descriptors
#define I2C_SERVER_SD_STATUS_CHANGE 0x13   // SD card presence changed; payload[0] = 0x00 not present, 0x01 present
#define I2C_SERVER_RESCAN_ACK 0x14         // ZuluSCSI: rescan taken; payload = [generation_hi][generation_lo][result] of the last completed rescan

#define I2C_SERVER_SD_NOT_PRESENT 0x00
#define I2C_SERVER_SD_PRESENT     0x01

#define I2C_SERVER_FW_UPGRADE_START 0x00
#define I2C_SERVER_FW_UPGRADE_FINISH 0x01
#define I2C_SERVER_FW_UPGRADE_ABORT 0x02
#define I2C_SERVER_FW_UPGRADE_RETRY 0x03

#define I2C_CLIENT_NOOP 0x0
#define I2C_CLIENT_API_VERSION 0x01
#define I2C_CLIENT_UPDATE_FW_ACK 0x03
#define I2C_CLIENT_ACK_SPECIAL_LEN 0xFFFF
#define I2C_CLIENT_ACK_CRC_UPGRADE_COMPLETE 0x00000000
#define I2C_CLIENT_FETCH_FILENAMES 0x09
#define I2C_CLIENT_SUBSCRIBE_STATUS_JSON 0xA
#define I2C_CLIENT_LOAD_IMAGE 0xB
#define I2C_CLIENT_EJECT_IMAGE 0xC
#define I2C_CLIENT_FETCH_IMAGES_JSON 0xD
#define I2C_CLIENT_FETCH_SSID 0xE
#define I2C_CLIENT_FETCH_SSID_PASS 0xF
#define I2C_CLIENT_FETCH_ITR_IMAGE 0x10
#define I2C_CLIENT_IP_ADDRESS 0x11
#define I2C_CLIENT_LOG_MSG 0x12
#define I2C_CLIENT_FETCH_DEVICE_LIST 0x13  // ZuluSCSI: request list of removable SCSI devices
#define I2C_CLIENT_INSERT_MEDIA 0x14       // ZuluSCSI: close tray / insert media; payload[0]=scsi_id
#define I2C_CLIENT_RESCAN_SD_CARD 0x15     // ZuluSCSI: rescan the SD card (images, Create_ files, zuluscsi.ini)
#define I2C_CLIENT_RESET_QUEUE 0xFF

#ifndef I2C_CMD_RETRY_MS
#define I2C_CMD_RETRY_MS 500
#endif

#ifndef WIFI_CONNECT_TIMEOUT_MS
#define WIFI_CONNECT_TIMEOUT_MS 20000
#endif
