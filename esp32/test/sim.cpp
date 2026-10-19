/**
 * ZuluControl-firmware ESP32 port: host test harness
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * https://www.gnu.org/licenses/gpl-3.0.html
 **/

// The master side follows ZuluSCSI-firmware lib/ZuluSCSI_WebUI_RP2MCU
// (ZuluSCSI_WebUI.cpp, ZuluSCSI_WebUI_I2CServer.cpp) at amix/rescan-webui,
// statement for statement where it touches the wire; Wire, the SD card and
// the control API are replaced by the Bus and the Device list.

#include "sim.h"

#include <chrono>
#include <cstdio>
#include <cstring>
#include <thread>

#include "zc_controller.h"
#include "zc_protocol.h"

namespace sim {

static const int SPEED = 10;  // Virtual ms per real ms
static const auto kStart = std::chrono::steady_clock::now();

uint32_t Now() {
   auto real = std::chrono::steady_clock::now() - kStart;
   return (uint32_t)(std::chrono::duration_cast<std::chrono::microseconds>(real).count() * SPEED / 1000);
}

void Sleep(uint32_t ms) { std::this_thread::sleep_for(std::chrono::microseconds((uint64_t)ms * 1000 / SPEED)); }

void SleepUs(uint32_t us) { std::this_thread::sleep_for(std::chrono::nanoseconds((uint64_t)us * 1000 / SPEED)); }

// ── Bus ─────────────────────────────────────────────────────────────────────

void Bus::Flush() {
   if (!held.empty()) {
      link->OnReceive(held.data(), held.size());
      held.clear();
   }
}

void Bus::EndBurst() {
   std::lock_guard<std::mutex> guard(mutex);
   Flush();
}

bool Bus::Write(const uint8_t* data, size_t length) {
   std::lock_guard<std::mutex> guard(mutex);
   if (!slavePresent) return false;
   writes++;
   if (length == 0) return true;  // Address-only probe: the driver reports nothing
   if (mergeWrites) {
      held.insert(held.end(), data, data + length);
   } else {
      link->OnReceive(data, length);
   }
   return true;
}

size_t Bus::Read(uint8_t* out, size_t length) {
   std::lock_guard<std::mutex> guard(mutex);
   if (!slavePresent) return 0;
   reads++;
   Flush();  // The driver hands over pending bytes before the request callback
   uint8_t reply[BUFFER_LENGTH];
   size_t n = link->OnRequest(reply);
   if (n != length) {
      // The slave must answer exactly what the master reads: fewer bytes
      // would read as 0xFF, more would be dropped by the FIFO reset.
      protocolErrors++;
      fprintf(stderr, "  bus: master read %zu, slave offered %zu\n", length, n);
   }
   for (size_t i = 0; i < length; i++) out[i] = i < n ? reply[i] : 0xFF;
   return length;
}

// ── Master ──────────────────────────────────────────────────────────────────

#define WIRE_BUFFER_SIZE 256
#define WEBUI_MAX_MSG_SIZE 512
#define POLL_INTERVAL_MS 150
#define STATUS_INTERVAL_MS 3000
#define WAIT_TIMEOUT_MS 5000
#define DETECT_INTERVAL_MS 1000

ZuluMaster::ZuluMaster(Bus& bus) : bus_(bus) {}

void ZuluMaster::Log(const std::string& line) {
   char stamp[24];
   snprintf(stamp, sizeof(stamp), "[%ums] ", Now());
   log.push_back(stamp + line);
}

bool ZuluMaster::Elapsed(uint32_t start, uint32_t period) { return (uint32_t)(Now() - start) >= period; }

bool ZuluMaster::Running() {
   std::lock_guard<std::mutex> guard(mutex);
   return state_ == State::Running;
}

bool ZuluMaster::Subscribed() {
   std::lock_guard<std::mutex> guard(mutex);
   return subscribed_;
}

void ZuluMaster::DetectClient() {
   i2cRunning_ = true;  // g_wire.begin()
   if (bus_.Write(nullptr, 0)) {
      i2cClaimed_ = true;
      Log("WebUI I2C: client detected at 0x45, I2C bus claimed");
   } else if (!i2cClaimed_) {
      i2cRunning_ = false;  // g_wire.end()
   }
}

bool ZuluMaster::Send(uint8_t command, const uint8_t* payload, uint16_t length) {
   if (length > WEBUI_MAX_MSG_SIZE) {
      Log("WebUI I2C: send truncated");
      length = WEBUI_MAX_MSG_SIZE;
   }
   uint16_t sent = 0;
   bool first = true;
   while (first || (payload != nullptr && sent < length)) {
      std::vector<uint8_t> tx;
      size_t room = WIRE_BUFFER_SIZE;
      if (first) {
         tx.push_back(command);
         tx.push_back((uint8_t)(length >> 8));
         tx.push_back((uint8_t)(length & 0xFF));
         room -= 3;
         first = false;
      }
      if (payload != nullptr && sent < length) {
         size_t chunk = length - sent;
         if (chunk > room) chunk = room;
         tx.insert(tx.end(), payload + sent, payload + sent + chunk);
         sent += chunk;
      }
      if (!i2cRunning_ || !bus_.Write(tx.data(), tx.size())) {
         webuiPresent_ = false;
         return false;
      }
   }
   webuiPresent_ = true;
   return true;
}

bool ZuluMaster::Send(uint8_t command, const char* text) {
   return Send(command, (const uint8_t*)text, text ? (uint16_t)strlen(text) : 0);
}

bool ZuluMaster::Receive(uint8_t* cmd, uint8_t* payload, uint16_t* length) {
   *cmd = I2C_CLIENT_NOOP;
   *length = 0;
   if (payload) payload[0] = 0;

   uint8_t header[3];
   size_t got = i2cRunning_ ? bus_.Read(header, 3) : 0;
   if (got < 3) {
      webuiPresent_ = (got > 0);
      return false;
   }
   webuiPresent_ = true;
   *cmd = header[0];
   *length = (uint16_t)((header[1] << 8) | header[2]);
   if (*cmd == I2C_CLIENT_NOOP) {
      *length = 0;
      return true;
   }
   if (*length == 0) return true;
   if (*length > WEBUI_MAX_MSG_SIZE) {
      Log("WebUI I2C: received oversized message length, ignoring");
      *length = 0;
      *cmd = I2C_CLIENT_NOOP;
      return false;
   }
   uint16_t remaining = *length;
   uint8_t* ptr = payload;
   while (remaining > 0) {
      uint8_t chunk = remaining > 8 ? 8 : (uint8_t)remaining;
      uint8_t buf[8];
      size_t rx = bus_.Read(buf, chunk);
      if (rx < chunk) {
         Log("WebUI I2C: short payload read");
         break;
      }
      if (ptr) {
         memcpy(ptr, buf, rx);
         ptr += rx;
      }
      remaining -= rx;
   }
   if (payload) payload[*length] = 0;
   return true;
}

Device* ZuluMaster::Find(uint8_t id) {
   for (auto& d : devices) {
      if (d.id == id) return &d;
   }
   return nullptr;
}

void ZuluMaster::DropSubscription() {
   std::lock_guard<std::mutex> guard(mutex);
   subscribed_ = false;
}

std::string ZuluMaster::StatusJson() {
   std::lock_guard<std::mutex> guard(mutex);
   return BuildStatusJson();
}

void ZuluMaster::SendStatusJson() { Send(I2C_SERVER_SYSTEM_STATUS_JSON, BuildStatusJson().c_str()); }

std::string ZuluMaster::BuildStatusJson() {
   char json[480] = {0};
   int pos = 0;
   if (rescanSupported) {
      pos += snprintf(json + pos, sizeof(json) - pos,
                      "{\"sdPresent\":%s, \"rescanGeneration\":%d, \"rescanResult\":%d, \"devices\":[",
                      sdReady ? "true" : "false", (int)rescanGeneration, (int)rescanResult);
   } else {
      pos += snprintf(json + pos, sizeof(json) - pos, "{\"sdPresent\":%s, \"devices\":[", sdReady ? "true" : "false");
   }
   int d = 0;
   for (auto& dev : devices) {
      if (pos >= (int)sizeof(json) - 80) break;
      if (d++ > 0) json[pos++] = ',';
      pos += snprintf(json + pos, sizeof(json) - pos, "{\"id\":%d,\"type\":\"%s\",\"image\":\"%s\",\"ejected\":%s}",
                      dev.id, dev.type.c_str(), dev.image.substr(0, 47).c_str(), dev.ejected ? "true" : "false");
   }
   pos += snprintf(json + pos, sizeof(json) - pos, "]}");
   return json;
}

void ZuluMaster::SendDeviceListJson() {
   std::string json = "[";
   for (size_t i = 0; i < devices.size(); i++) {
      if (i > 0) json += ",";
      json += "{\"id\":" + std::to_string(devices[i].id) + ",\"type\":\"" + devices[i].type + "\"}";
   }
   json += "]";
   Send(I2C_SERVER_DEVICE_LIST_JSON, json.c_str());
}

void ZuluMaster::SendFilenamesForDevice(uint8_t id) {
   uint8_t hdr[1] = {id};
   Send(I2C_SERVER_UPDATE_FILENAME_CACHE, hdr, 1);
   Device* dev = Find(id);
   if (dev) {
      for (auto& name : dev->images) {
         std::vector<uint8_t> payload;
         payload.push_back(id);
         std::string path = "/" + name;
         payload.insert(payload.end(), path.begin(), path.end());
         Send(I2C_SERVER_IMAGE_FILENAME, payload.data(), (uint16_t)payload.size());
      }
   }
   Send(I2C_SERVER_IMAGE_FILENAME, hdr, 1);
}

void ZuluMaster::SendAllFilenames() {
   for (auto& dev : devices) SendFilenamesForDevice(dev.id);
}

void ZuluMaster::SendImagesJson(uint8_t id) {
   Device* dev = Find(id);
   if (dev) {
      int idx = 0;
      for (auto& name : dev->images) {
         char jbuf[200];
         int jlen = snprintf(jbuf, sizeof(jbuf) - 1,
                             "{\"idx\":%d,\"filename\":\"%s\",\"path\":\"/%s\",\"size\":%llu,\"isDir\":false}", idx++,
                             name.c_str(), name.c_str(), 1048576ULL);
         std::vector<uint8_t> payload;
         payload.push_back(id);
         payload.insert(payload.end(), jbuf, jbuf + jlen);
         Send(I2C_SERVER_IMAGE_JSON, payload.data(), (uint16_t)payload.size());
      }
   }
   uint8_t end[1] = {id};
   Send(I2C_SERVER_IMAGE_JSON, end, 1);
}

void ZuluMaster::HandleClientMessage(uint8_t cmd, const uint8_t* payload, uint16_t length) {
   switch (cmd) {
      case I2C_CLIENT_NOOP:
         break;
      case I2C_CLIENT_API_VERSION:
         state_ = State::SendReset;
         subscribed_ = false;
         break;
      case I2C_CLIENT_SUBSCRIBE_STATUS_JSON: {
         subscribed_ = true;
         SendStatusJson();
         uint8_t sd[1] = {(uint8_t)(sdReady ? I2C_SERVER_SD_PRESENT : I2C_SERVER_SD_NOT_PRESENT)};
         Send(I2C_SERVER_SD_STATUS_CHANGE, sd, 1);
         SendAllFilenames();
         lastStatusMs_ = Now();
         break;
      }
      case I2C_CLIENT_FETCH_DEVICE_LIST:
         SendDeviceListJson();
         break;
      case I2C_CLIENT_FETCH_FILENAMES:
         SendFilenamesForDevice(length > 0 ? payload[0] : 0);
         break;
      case I2C_CLIENT_FETCH_IMAGES_JSON:
      case I2C_CLIENT_FETCH_ITR_IMAGE:
         SendImagesJson(length > 0 ? payload[0] : 0);
         break;
      case I2C_CLIENT_LOAD_IMAGE: {
         if (length < 2) break;
         Device* dev = Find(payload[0]);
         std::string path((const char*)payload + 1, length - 1);
         if (dev) {
            dev->image = path.substr(path.rfind('/') + 1);
            dev->ejected = false;
            Log("WebUI: loaded " + path + " on SCSI ID " + std::to_string(payload[0]));
         }
         if (subscribed_) SendStatusJson();
         break;
      }
      case I2C_CLIENT_EJECT_IMAGE: {
         Device* dev = Find(length > 0 ? payload[0] : 0);
         if (dev) dev->ejected = true;
         if (subscribed_) SendStatusJson();
         break;
      }
      case I2C_CLIENT_INSERT_MEDIA: {
         Device* dev = Find(length > 0 ? payload[0] : 0);
         if (dev) dev->ejected = false;
         if (subscribed_) SendStatusJson();
         break;
      }
      case I2C_CLIENT_RESCAN_SD_CARD:
         if (!rescanSupported) {
            Log("WebUI: unhandled client command 0x21");
            break;
         }
         {
            uint8_t ack[3] = {(uint8_t)(rescanGeneration >> 8), (uint8_t)rescanGeneration, rescanResult};
            rescanRequested = true;
            Log("SD card rescan requested from WebUI");
            Send(I2C_SERVER_RESCAN_ACK, ack, sizeof(ack));
         }
         break;
      case I2C_CLIENT_FETCH_SSID:
         Send(I2C_SERVER_SSID, ssid.c_str());
         break;
      case I2C_CLIENT_FETCH_SSID_PASS:
         Send(I2C_SERVER_SSID_PASS, pass.c_str());
         break;
      case I2C_CLIENT_IP_ADDRESS:
         lastIp.assign((const char*)payload, length);
         Send(I2C_SERVER_IP_ADDRESS_ACK);
         break;
      case I2C_CLIENT_LOG_MSG:
         if (length > 1) Log(std::string("WebUI board: ") + (const char*)(payload + 1));
         break;
      default:
         Log("WebUI: unhandled client command " + std::to_string(cmd));
         break;
   }
}

void ZuluMaster::RescanPoll() {
   std::lock_guard<std::mutex> guard(mutex);
   if (!rescanRequested) return;
   rescanRequested = false;
   if (enabled_ && subscribed_ && state_ == State::Running) SendAllFilenames();  // NotifySDCardRemoved
   rescanResult = 0;
   if (enabled_ && subscribed_ && state_ == State::Running) SendAllFilenames();  // NotifySDCardReady
   rescanGeneration++;
   Log("SD card rescan done, generation " + std::to_string(rescanGeneration));
}

void ZuluMaster::SendFwUpgradeRequest(uint8_t request) { Send(I2C_SERVER_UPDATE_FW_REQUEST, &request, 1); }

bool ZuluMaster::ReadFwUpgradeAck(uint16_t* length, uint32_t* crc, uint32_t timeoutMs) {
   uint8_t payload[WEBUI_MAX_MSG_SIZE + 1];
   uint32_t start = Now();
   while (true) {
      uint8_t cmd = I2C_CLIENT_NOOP;
      uint16_t len = 0;
      if (Receive(&cmd, payload, &len) && cmd == I2C_CLIENT_UPDATE_FW_ACK && len == 6) {
         *length = (uint16_t)((payload[0] << 8) | payload[1]);
         *crc = ((uint32_t)payload[2] << 24) | ((uint32_t)payload[3] << 16) | ((uint32_t)payload[4] << 8) | payload[5];
         return true;
      }
      if (Elapsed(start, timeoutMs)) return false;
      SleepUs(200);
   }
}

void ZuluMaster::UpgradeFirmware(const std::vector<uint8_t>& file) {
   SendFwUpgradeRequest(I2C_SERVER_FW_UPGRADE_START);
   const size_t chunkSize = 2048;
   size_t offset = 0;
   while (true) {
      size_t bytesRead = file.size() - offset < chunkSize ? file.size() - offset : chunkSize;
      if (bytesRead == 0) {
         Log("Finished sending ZuluControl-firmware file");
         break;
      }
      const uint8_t* buffer = file.data() + offset;
      bool chunkOk = false;
      for (int attempt = 0; attempt < 3 && !chunkOk; attempt++) {
         if (attempt > 0) Sleep(2);
         std::vector<uint8_t> tx = {I2C_SERVER_UPDATE_FW_DATA, (uint8_t)(bytesRead >> 8), (uint8_t)bytesRead};
         tx.insert(tx.end(), buffer, buffer + bytesRead);
         uint32_t sentCrc = zc::Crc32(buffer, bytesRead);
         if (!bus_.Write(tx.data(), tx.size())) {
            Log("-- Failed to send firmware chunk");
            continue;
         }
         uint16_t ackLength = 0;
         uint32_t ackCrc = 0;
         if (!ReadFwUpgradeAck(&ackLength, &ackCrc, 2000)) {
            Log("-- WebUI I2C client did not acknowledge the firmware chunk at offset: " + std::to_string(offset));
            continue;
         }
         if (ackLength != bytesRead || ackCrc != sentCrc) {
            Log("-- Error: WebUI I2C client ack mismatch at offset: " + std::to_string(offset));
            SendFwUpgradeRequest(I2C_SERVER_FW_UPGRADE_RETRY);
            continue;
         }
         chunkOk = true;
      }
      if (!chunkOk) {
         Log("-- Error: firmware chunk failed after 3 attempts at offset: " + std::to_string(offset));
         SendFwUpgradeRequest(I2C_SERVER_FW_UPGRADE_ABORT);
         return;
      }
      offset += bytesRead;
      if (bytesRead < chunkSize) {
         Log("-- Finished sending ZuluControl-firmware file");
         break;
      }
   }
   SendFwUpgradeRequest(I2C_SERVER_FW_UPGRADE_FINISH);
   uint16_t finishLength = 0;
   uint32_t finishCrc = 0;
   bool acked = ReadFwUpgradeAck(&finishLength, &finishCrc, 3000);
   if (acked && finishLength == 0xFFFF && finishCrc == 0) {
      Log("-- ZuluControl-firmware update confirmed, device is rebooting. Removing file");
      firmwareFileRemoved_ = true;
   } else {
      Log("-- Warning: did not receive confirmation that the ZuluControl-firmware update succeeded");
   }
}

void ZuluMaster::Boot(const std::vector<uint8_t>* firmwareFile) {
   std::lock_guard<std::mutex> guard(mutex);
   i2cRunning_ = false;
   i2cClaimed_ = false;
   webuiPresent_ = false;
   subscribed_ = false;
   firmwareFileRemoved_ = false;
   DetectClient();
   if (firmwareFile && i2cClaimed_) UpgradeFirmware(*firmwareFile);
   if (!redetectSupported && !i2cClaimed_) {
      // Stock zuluscsi_setup(): zuluWebUIInit() only after a successful probe
      state_ = State::Disabled;
      enabled_ = false;
      return;
   }
   if (ssid.empty()) {
      state_ = State::Disabled;
      enabled_ = false;
      return;
   }
   state_ = State::Searching;
   enabled_ = true;
   lastPollMs_ = Now();
   lastDetectMs_ = 0;
}

void ZuluMaster::Task() {
   std::lock_guard<std::mutex> guard(mutex);
   if (!enabled_) return;
   if (!Elapsed(lastPollMs_, POLL_INTERVAL_MS)) return;
   lastPollMs_ = Now();

   static uint8_t rxPayload[WEBUI_MAX_MSG_SIZE + 1];
   uint8_t rxCmd = I2C_CLIENT_NOOP;
   uint16_t rxLength = 0;

   switch (state_) {
      case State::Searching: {
         if (!i2cClaimed_) {
            if (!redetectSupported) break;
            if (!Elapsed(lastDetectMs_, DETECT_INTERVAL_MS)) break;
            lastDetectMs_ = Now();
            DetectClient();
            if (!i2cClaimed_) break;
            Log("WebUI: client detected late, " + std::to_string(Now()) + " ms after boot");
         }
         bool got = Receive(&rxCmd, rxPayload, &rxLength);
         if (got || webuiPresent_) state_ = State::SendReset;
         break;
      }
      case State::SendReset:
         if (Send(I2C_SERVER_RESET)) state_ = State::SendAPIVer;
         break;
      case State::SendAPIVer:
         if (Send(I2C_SERVER_API_VERSION, I2C_API_VERSION " ZuluSCSI")) {
            waitStartMs_ = Now();
            state_ = State::WaitAPIVer;
         }
         break;
      case State::WaitAPIVer: {
         bool got = Receive(&rxCmd, rxPayload, &rxLength);
         if (got && rxCmd == I2C_CLIENT_API_VERSION) {
            Log(std::string("WebUI: I2C Client API version: ") + (const char*)rxPayload);
            state_ = State::SendSSID;
         } else if (Elapsed(waitStartMs_, WAIT_TIMEOUT_MS)) {
            Log("WebUI: timeout waiting for board API version, retrying");
            state_ = State::SendReset;
         }
         break;
      }
      case State::SendSSID:
         if (Send(I2C_SERVER_SSID, ssid.c_str())) state_ = State::SendPassword;
         break;
      case State::SendPassword:
         if (Send(I2C_SERVER_SSID_PASS, pass.c_str())) {
            state_ = staticIp.empty() ? State::SendConnect : State::SendStaticIP;
         }
         break;
      case State::SendStaticIP:
         Send(I2C_SERVER_STATIC_IP, ("ip" + staticIp).c_str());
         Send(I2C_SERVER_STATIC_IP, ("nm" + netmask).c_str());
         Send(I2C_SERVER_STATIC_IP, ("gw" + gateway).c_str());
         state_ = State::SendConnect;
         break;
      case State::SendConnect:
         if (Send(I2C_SERVER_WIFI_CONNECT)) {
            waitStartMs_ = Now();
            state_ = State::WaitIP;
         }
         break;
      case State::WaitIP: {
         bool got = Receive(&rxCmd, rxPayload, &rxLength);
         if (got && rxCmd == I2C_CLIENT_IP_ADDRESS) {
            lastIp.assign((const char*)rxPayload, rxLength);
            Log("WebUI: board connected, IP: " + lastIp);
            Send(I2C_SERVER_IP_ADDRESS_ACK);
            state_ = State::Running;
         } else if (got && rxCmd != I2C_CLIENT_NOOP) {
            HandleClientMessage(rxCmd, rxPayload, rxLength);
         } else if (Elapsed(waitStartMs_, 60000)) {
            Log("WebUI: timeout waiting for board IP address, retrying handshake");
            state_ = State::SendReset;
         }
         break;
      }
      case State::Running: {
         bool got = Receive(&rxCmd, rxPayload, &rxLength);
         if (!webuiPresent_) {
            Log("WebUI: board lost, searching again");
            state_ = State::Searching;
            subscribed_ = false;
            break;
         }
         if (got && rxCmd != I2C_CLIENT_NOOP) HandleClientMessage(rxCmd, rxPayload, rxLength);
         if (subscribed_ && Elapsed(lastStatusMs_, STATUS_INTERVAL_MS)) {
            SendStatusJson();
            uint8_t sd[1] = {(uint8_t)(sdReady ? I2C_SERVER_SD_PRESENT : I2C_SERVER_SD_NOT_PRESENT)};
            Send(I2C_SERVER_SD_STATUS_CHANGE, sd, 1);
            lastStatusMs_ = Now();
         }
         break;
      }
      default:
         break;
   }
}

}  // namespace sim
