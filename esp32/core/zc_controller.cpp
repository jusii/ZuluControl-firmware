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

// Ported from the Pico build's src/main.cpp. The handlers keep its names,
// order and messages so the two can be read side by side; the differences
// are listed in esp32/README.md.

#include "zc_controller.h"

#include <cstdio>
#include <cstdlib>
#include <algorithm>
#include <cstring>

#include "url_decode.h"

namespace zc {

static const char* kApiMismatchMessage =
   ", \"message\":\"API major version mismatch. Please update both devices to the latest firmware. "
   "<br/> <a href='https://github.com/ZuluIDE/ZuluIDE-HTTP-PicoW/releases'>ZuluControl firmware</a>\"";

uint32_t Crc32(const uint8_t* data, size_t length) {
   // Reflected CRC-32/ISO-HDLC, polynomial 0xEDB88320, seed and final XOR
   // 0xFFFFFFFF: the server's convention for firmware chunk acks.
   static uint32_t table[256];
   static bool ready = false;
   if (!ready) {
      for (uint32_t i = 0; i < 256; i++) {
         uint32_t c = i;
         for (int k = 0; k < 8; k++) c = (c & 1u) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
         table[i] = c;
      }
      ready = true;
   }
   uint32_t crc = 0xFFFFFFFFu;
   for (size_t i = 0; i < length; i++) crc = table[(crc ^ data[i]) & 0xFF] ^ (crc >> 8);
   return crc ^ 0xFFFFFFFFu;
}

bool ParseIPv4(const char* text, uint32_t* out) {
   uint32_t parts[4];
   const char* p = text;
   for (int i = 0; i < 4; i++) {
      if (*p < '0' || *p > '9') return false;
      uint32_t v = 0;
      int digits = 0;
      while (*p >= '0' && *p <= '9') {
         v = v * 10 + (uint32_t)(*p++ - '0');
         if (++digits > 3 || v > 255) return false;
      }
      parts[i] = v;
      if (i < 3) {
         if (*p != '.') return false;
         p++;
      }
   }
   if (*p != '\0') return false;
   *out = parts[0] | (parts[1] << 8) | (parts[2] << 16) | (parts[3] << 24);
   return true;
}

static const std::string* FindParam(const HttpQuery& query, const char* name) {
   for (const auto& kv : query.params) {
      if (kv.first == name) return &kv.second;
   }
   return nullptr;
}

static uint8_t ScsiIdParam(const HttpQuery& query) {
   const std::string* v = FindParam(query, "scsiId");
   return v ? (uint8_t)atoi(v->c_str()) : 0;
}

Controller::Controller(SlaveLink& link, ControllerPlatform& platform, const char* fwVersion)
   : link_(link), platform_(platform), fwVersion_(fwVersion) {
   filenamesJson_.assign(FILENAMES_JSON_CACHE_SIZE, 0);
   for (int i = 0; i < kMaxScsiIds; i++) filenamesScsiId_[i] = -1;
   fwStaged_.reserve(MAX_MSG_SIZE);
}

void Controller::Log(const char* format, ...) {
   va_list args;
   va_start(args, format);
   platform_.VLog(format, args);
   va_end(args);
}

void Controller::LogMessageToServer(LogType type, const char* format, ...) {
   char payload[MAX_CLIENT_MSG_SIZE + 1] = {0};
   payload[0] = (type == LogType::Debug) ? 'd' : 'n';
   va_list args;
   va_start(args, format);
   vsnprintf(payload + 1, sizeof(payload) - 1, format, args);
   va_end(args);
   Log("%s\n", payload + 1);
   link_.Enqueue(I2C_CLIENT_LOG_MSG, payload);
}

bool Controller::Elapsed(uint32_t start, uint32_t ms) {
   return (uint32_t)(platform_.Millis() - start) > ms;
}

void Controller::Reset() {
   link_.ResetQueue();
   staticIp_ = StaticIp();
}

State Controller::GetState() {
   std::lock_guard<std::recursive_mutex> guard(mutex_);
   return programState_;
}

DeviceType Controller::GetDeviceType() {
   std::lock_guard<std::recursive_mutex> guard(mutex_);
   return deviceType_;
}

void Controller::Start() {
   std::lock_guard<std::recursive_mutex> guard(mutex_);
   char buffer[160];
   snprintf(buffer, sizeof(buffer),
            "{\"clientAPIVersion\":\"%s\", \"serverAPIVersion\": \"server failed to send version\", \"deviceType\":\"Unknown\"}",
            I2C_API_VERSION);
   versionJson_ = buffer;
   uint32_t now = platform_.Millis();
   blinkStart_ = now;
   sendIpStart_ = now;
   waitingStart_ = now;
   Log("Starting.\n");
}

static const char* StateName(State state) {
   switch (state) {
      case State::WaitForAPIVersion: return "WaitForAPIVersion";
      case State::WaitingForSSID: return "WaitingForSSID";
      case State::WaitingForPassword: return "WaitingForPassword";
      case State::WaitingForConnect: return "WaitingForConnect";
      case State::WIFIInit: return "WIFIInit";
      case State::WIFIDown: return "WIFIDown";
      case State::FirmwareUpgradeI2C: return "FirmwareUpgradeI2C";
      case State::Normal: return "Normal";
      default: return "Unknown";
   }
}

std::string Controller::HealthFields() {
   std::lock_guard<std::recursive_mutex> guard(mutex_);
   const char* device = deviceType_ == DeviceType::ZuluSCSI ? "ZuluSCSI"
                        : deviceType_ == DeviceType::ZuluIDE ? "ZuluIDE" : "Unknown";
   const char* ipAck = ipAddrState_ == IPAddressState::Received ? "received"
                       : ipAddrState_ == IPAddressState::Sending ? "sending" : "none";
   long statusAge = lastStatusMs_ ? (long)(platform_.Millis() - lastStatusMs_) : -1;
   char buffer[256];
   snprintf(buffer, sizeof(buffer),
            "\"state\": \"%s\", \"deviceType\": \"%s\", \"ipAddressAck\": \"%s\", "
            "\"statusAgeMs\": %ld, \"sdPresent\": %s, \"firmwareConfirmed\": %s",
            StateName(programState_), device, ipAck, statusAge, sdPresent_ ? "true" : "false",
            firmwareMarkedGood_ ? "true" : "false");
   return buffer;
}

// ── I2C message handlers ────────────────────────────────────────────────────

void Controller::ProcessServerAPIVersion(const uint8_t* message, size_t length) {
   std::string json = "{\"clientAPIVersion\":\"";
   json += I2C_API_VERSION;
   json += "\"";
   Log("Client API version: v%s\n", I2C_API_VERSION);

   json += ", \"clientFWVersion\":\"";
   json += fwVersion_;
   json += "\"";
   json += ", \"clientPlatform\":\"";
   json += kClientPlatform;
   json += "\"";

   bool matchingMajorVersion = false;
   unsigned long clientMajorVersion = strtoul(I2C_API_VERSION, nullptr, 10);

   // Detect device type from version string: "4.0.0 ZuluSCSI" or "4.0.0 ZuluIDE"
   const char* deviceName = "ZuluIDE";  // default for backwards compatibility
   if (length > 0) {
      serverAPIVersion_ = std::string((const char*)message, length);
      json += ", \"serverAPIVersion\":\"";
      json.append((const char*)message, length < MAX_MSG_SIZE - 100 ? length : MAX_MSG_SIZE - 100);
      json += "\"";
      Log("Server API version: v%s\n", serverAPIVersion_.c_str());

      if (memchr(message, '.', length) != nullptr) {
         unsigned long serverMajorVersion = strtoul((const char*)message, nullptr, 10);
         if (serverMajorVersion > 0 && serverMajorVersion == clientMajorVersion) {
            matchingMajorVersion = true;
         }
      }

      const char* space = (const char*)memchr(message, ' ', length);
      if (space != nullptr && (space + 1) < ((const char*)message + length)) {
         const char* parsedName = space + 1;
         size_t nameLength = length - (size_t)(parsedName - (const char*)message);
         if (nameLength >= 8 && strncmp(parsedName, "ZuluSCSI", 8) == 0) {
            deviceName = "ZuluSCSI";
            deviceType_ = DeviceType::ZuluSCSI;
            Log("Detected device: ZuluSCSI\n");
         } else if (nameLength >= 7 && strncmp(parsedName, "ZuluIDE", 7) == 0) {
            deviceName = "ZuluIDE";
            deviceType_ = DeviceType::ZuluIDE;
            Log("Detected device: ZuluIDE\n");
         }
      } else {
         deviceType_ = DeviceType::ZuluIDE;
         Log("No device name in version string, assuming ZuluIDE\n");
      }
   } else {
      json += ", \"serverAPIVersion\":\"Unknown\"";
      Log("Error: no API version received from server\n");
      deviceType_ = DeviceType::ZuluIDE;
   }

   json += ", \"deviceType\":\"";
   json += deviceName;
   json += "\"";

   if (!matchingMajorVersion) {
      json += kApiMismatchMessage;
      Log("Warning: major versions between client and server do not match. Please upgrade both devices.\n");
   }

   json += "}";
   versionJson_ = json;
   link_.ResetQueue();
   if (deviceType_ == DeviceType::ZuluSCSI) {
      link_.Enqueue(I2C_CLIENT_API_VERSION, I2C_API_VERSION);
   }
   programState_ = State::WaitingForSSID;
}

void Controller::ProcessSystemStatus(const uint8_t* message, size_t length) {
   currentStatus_.assign((const char*)message, length < MAX_MSG_SIZE ? length : MAX_MSG_SIZE - 1);
   lastStatusMs_ = platform_.Millis();
}

void Controller::ProcessUpdateFilenames(const uint8_t* message, size_t length) {
   uint8_t incomingId = 0;  // ZuluIDE always uses slot 0
   if (deviceType_ == DeviceType::ZuluSCSI) {
      incomingId = (length > 0) ? message[0] : 0xFF;
      if (incomingId >= kMaxScsiIds) {
         Log("Ignoring filename cache update for invalid SCSI ID %u\n", incomingId);
         return;
      }
   }

   // Reset the entire buffer only after an overflow; a cached-ID update
   // appends after the write pointer and moves only that ID's pointer.
   if (filenamesOverflow_) {
      Log("Resetting filename buffer after overflow\n");
      std::fill(filenamesJson_.begin(), filenamesJson_.end(), 0);
      for (int i = 0; i < kMaxScsiIds; i++) filenamesScsiId_[i] = -1;
      filenamesWrite_ = 0;
      filenamesOverflow_ = false;
   }

   Log("Beginning filename cache update for %s ID %u\n",
       deviceType_ == DeviceType::ZuluSCSI ? "SCSI" : "IDE", incomingId);
   filenamesActiveId_ = incomingId;
   filenamesIdStart_ = filenamesWrite_;
   filenameState_ = FilenameCacheState::Start;
}

void Controller::ProcessFilename(const uint8_t* message, size_t length) {
   const uint8_t* data = message;
   size_t dataLength = length;

   if (deviceType_ == DeviceType::ZuluSCSI && length > 0) {
      uint8_t incomingId = message[0];
      if (incomingId != filenamesActiveId_) return;
      data = message + 1;
      dataLength = length - 1;
   }

   if (filenamesActiveId_ >= kMaxScsiIds) return;
   if (filenamesOverflow_) return;

   const size_t end = filenamesJson_.size();
   char* buf = filenamesJson_.data();

   if (filenameState_ == FilenameCacheState::Start) {
      const char* hdr = "{\"filenames\":[";
      size_t hdrLength = strlen(hdr);
      if (filenamesWrite_ + hdrLength + 3 > end) {
         Log("Filename cache overflowed after init\n");
         filenamesOverflow_ = true;
         filenameState_ = FilenameCacheState::Overflow;
         return;
      }
      memcpy(buf + filenamesWrite_, hdr, hdrLength);
      filenamesWrite_ += hdrLength;
   }

   if (dataLength > 0) {
      bool first = (filenameState_ == FilenameCacheState::Start);
      size_t needed = (first ? 1 : 2) + dataLength + 1 + 3;
      if (filenamesWrite_ + needed > end) {
         Log("Filename cache overflowed\n");
         filenamesOverflow_ = true;
         filenameState_ = FilenameCacheState::Overflow;
         return;
      }
      if (!first) buf[filenamesWrite_++] = ',';
      buf[filenamesWrite_++] = '"';
      memcpy(buf + filenamesWrite_, data, dataLength);
      filenamesWrite_ += dataLength;
      buf[filenamesWrite_++] = '"';
      filenameState_ = FilenameCacheState::Fetching;
   } else if (filenameState_ == FilenameCacheState::Start || filenameState_ == FilenameCacheState::Fetching) {
      // End of list sentinel
      if (filenamesWrite_ + 3 > end) {
         Log("Filename cache overflowed at closing\n");
         filenamesOverflow_ = true;
         filenameState_ = FilenameCacheState::Overflow;
         return;
      }
      buf[filenamesWrite_++] = ']';
      buf[filenamesWrite_++] = '}';
      buf[filenamesWrite_++] = '\0';

      filenamesScsiId_[filenamesActiveId_] = (int)filenamesIdStart_;

      if (deviceType_ == DeviceType::ZuluSCSI) {
         Log("Cached filenames for SCSI ID %u\n", filenamesActiveId_);
         filenamesActiveId_ = 0xFF;
         filenameState_ = FilenameCacheState::Idle;
      } else {
         filenameState_ = FilenameCacheState::Full;
      }
   }
}

void Controller::ProcessImage(const uint8_t* message, size_t length) {
   const uint8_t* data = message;
   size_t dataLength = length;

   if (deviceType_ == DeviceType::ZuluSCSI && length > 0) {
      // [scsi_id][json...]; the end sentinel is just [scsi_id]
      data = message + 1;
      dataLength = length - 1;
   }

   if (dataLength > 0) {
      std::string image((const char*)data, dataLength);
      if (imageState_ == ImageCacheState::Iterating) {
         imageQueue_.push_back(image);
      } else {
         images_.push_back(image);
      }
   } else if (imageState_ == ImageCacheState::Iterating) {
      imageState_ = ImageCacheState::IteratingFinished;
   } else {
      RebuildImageJson();
      imageState_ = ImageCacheState::Full;
   }
}

void Controller::RebuildImageJson() {
   std::string json = "[";
   for (size_t i = 0; i < images_.size(); i++) {
      if (i > 0) json += ",";
      json += images_[i];
   }
   json += "]";
   imageJson_ = json;
   images_.clear();
}

// Credentials that arrive once WiFi is up answer a fetch the server read
// late; on the Pico they sent a connected board back into the handshake,
// where it waited for a WIFI_CONNECT that never came.
bool Controller::CredentialsExpected() {
   return programState_ != State::WIFIInit && programState_ != State::WIFIDown && programState_ != State::Normal &&
          programState_ != State::FirmwareUpgradeI2C;
}

void Controller::ProcessSSID(const uint8_t* message, size_t length) {
   if (!CredentialsExpected()) {
      Log("Ignoring a late WIFI SSID.\n");
      return;
   }
   if (length == 0) {
      Log("No WIFI SSID retrieved from server.\n");
      return;
   }
   wifiSSID_ = std::string((const char*)message, length);
   Log("Using WIFI SSID from the server.\n");
   link_.ResetQueue();
   programState_ = State::WaitingForPassword;
}

void Controller::ProcessPassword(const uint8_t* message, size_t length) {
   if (!CredentialsExpected()) {
      Log("Ignoring a late WIFI password.\n");
      return;
   }
   if (length > 0) {
      Log("Using WIFI password from the server.\n");
   } else {
      Log("WiFi password cleared, assuming open WiFi network.\n");
   }
   wifiPass_ = std::string((const char*)message, length);
   wifiPassSet_ = true;
   link_.ResetQueue();
   programState_ = State::WaitingForConnect;
}

void Controller::ProcessReset() {
   Log("Reset Received.\n");
   Reset();
   wifiRetryPending_ = false;
   programState_ = State::WaitForAPIVersion;
}

void Controller::ProcessStaticIP(const uint8_t* message, size_t length) {
   // As on the Pico, the flag ends up as the result of the last field parsed
   staticIp_.set = false;
   if (length <= 3) return;
   const char* ipData = (const char*)&message[2];
   if (strncmp("ip", (const char*)message, 2) == 0) {
      Log("Setting static IP to %s\n", ipData);
      staticIp_.set = ParseIPv4(ipData, &staticIp_.ip);
   } else if (strncmp("nm", (const char*)message, 2) == 0) {
      Log("Setting static IP netmask to %s\n", ipData);
      staticIp_.set = ParseIPv4(ipData, &staticIp_.netmask);
   } else if (strncmp("gw", (const char*)message, 2) == 0) {
      Log("Setting static IP gateway to %s\n", ipData);
      staticIp_.set = ParseIPv4(ipData, &staticIp_.gateway);
   }
}

void Controller::ProcessIPAddressAck() {
   bool wasSending = (ipAddrState_ == IPAddressState::Sending);
   ipAddrState_ = IPAddressState::Received;
   Log("Server received IP Address.\n");

   // The ack ends the server's handshake. A subscribe sent earlier in the
   // handshake can be lost to a queue reset or a handshake restart, so
   // subscribe again now that the server is in its running state.
   if (wasSending && deviceType_ == DeviceType::ZuluSCSI) {
      if (!link_.Enqueue(I2C_CLIENT_SUBSCRIBE_STATUS_JSON)) {
         Log("Failed to add subscribe to output queue.\n");
      }
      lastStatusMs_ = platform_.Millis();
   }

   // The server and the network both work with this image
   if (!firmwareMarkedGood_) {
      platform_.MarkFirmwareGood();
      firmwareMarkedGood_ = true;
   }
}

void Controller::ProcessDeviceList(const uint8_t* message, size_t length) {
   deviceListJson_.assign((const char*)message, length < MAX_MSG_SIZE - 1 ? length : MAX_MSG_SIZE - 1);
   Log("Received device list JSON (%zu bytes)\n", length);
}

void Controller::ProcessSDStatus(const uint8_t* message, size_t length) {
   if (length < 1) return;
   sdPresent_ = (message[0] == I2C_SERVER_SD_PRESENT);
   Log("SD card %s\n", sdPresent_ ? "present" : "not present");
}

void Controller::ProcessRescanAck(const uint8_t* message, size_t length) {
   if (length < 3) return;
   rescanGeneration_ = (uint16_t)((message[0] << 8) | message[1]);
   rescanResult_ = message[2];
   rescanAckedTicket_ = rescanTicket_;
   Log("Rescan request taken, last completed generation %u\n", rescanGeneration_);
}

// ── Firmware upgrade over I2C ───────────────────────────────────────────────

void Controller::CommitStagedChunk() {
   if (!fwStagedValid_) return;
   fwStagedValid_ = false;
   if (fwStream_.Active()) fwStream_.Feed(fwStaged_.data(), fwStaged_.size());
}

void Controller::ProcessUpgradeFirmwareRequest(const uint8_t* message, size_t length) {
   if (length != 1) {
      Log("Invalid firmware upgrade request received.\n");
      return;
   }

   switch (message[0]) {
      case I2C_SERVER_FW_UPGRADE_START:
         Log("Firmware upgrade request received: START\n");
         fwStagedValid_ = false;
         fwChunks_ = 0;
         fwStream_.Start(platform_.Firmware());
         programState_ = State::FirmwareUpgradeI2C;
         break;
      case I2C_SERVER_FW_UPGRADE_FINISH:
         Log("Firmware upgrade request received: FINISH\n");
         FinishUpgrade();
         break;
      case I2C_SERVER_FW_UPGRADE_ABORT:
         Log("Firmware upgrade request received: ABORT\n");
         fwStagedValid_ = false;
         fwStream_.Abort();
         programState_ = State::WaitForAPIVersion;
         break;
      case I2C_SERVER_FW_UPGRADE_RETRY:
         // The server saw a CRC/length mismatch on the chunk just acked:
         // forget it, it is sent again.
         Log("Firmware upgrade request received: RETRY\n");
         fwStagedValid_ = false;
         break;
      default:
         Log("Unknown firmware upgrade request received: %02X\n", message[0]);
         break;
   }
}

void Controller::ProcessUpgradeFirmwareData(const uint8_t* message, size_t length) {
   // A new chunk means the server accepted the ack of the previous one, so
   // that one can be written now.
   CommitStagedChunk();

   bool ok = fwStream_.Active() && !fwStream_.Failed();
   if (ok && fwChunks_ == 0) {
      const char* why = FirmwareStream::Probe(message, length);
      if (why) {
         Log("Refusing the firmware upgrade: %s\n", why);
         fwStream_.Abort();
         ok = false;
      }
   }
   if (!ok && fwStream_.Failed()) Log("Firmware upgrade failed: %s\n", fwStream_.Error());

   uint8_t ack[6] = {0};
   if (ok) {
      fwStaged_.assign(message, message + length);
      fwStagedValid_ = true;
      fwChunks_++;
      uint32_t crc = Crc32(message, length);
      ack[0] = (length >> 8) & 0xFF;
      ack[1] = length & 0xFF;
      ack[2] = (crc >> 24) & 0xFF;
      ack[3] = (crc >> 16) & 0xFF;
      ack[4] = (crc >> 8) & 0xFF;
      ack[5] = crc & 0xFF;
   }
   // A refused chunk is acked with length 0, which never matches: the server
   // retries it and then aborts, leaving its file in place.
   link_.Enqueue(I2C_CLIENT_UPDATE_FW_ACK, ack, sizeof(ack));
}

void Controller::FinishUpgrade() {
   CommitStagedChunk();
   programState_ = State::WaitForAPIVersion;
   if (!fwStream_.Active() || fwStream_.Failed()) {
      Log("I2C firmware upgrade interrupted: %s\n", fwStream_.Failed() ? fwStream_.Error() : "not started");
      fwStream_.Abort();
      return;
   }
   uint32_t written = fwStream_.Written();
   if (!fwStream_.Finish()) {
      Log("I2C firmware upgrade failed after %u bytes: %s\n", (unsigned)written, fwStream_.Error());
      return;
   }

   // Sentinel ack: length 0xFFFF, CRC 0. No chunk ack can carry it.
   uint8_t sentinel[6] = {0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00};
   link_.Enqueue(I2C_CLIENT_UPDATE_FW_ACK, sentinel, sizeof(sentinel));
   uint32_t start = platform_.Millis();
   while (!link_.OutputEmpty() && !Elapsed(start, 2000)) platform_.SleepMs(1);
   Log("I2C firmware upgrade finished, %u bytes. Rebooting\n", (unsigned)written);
   platform_.Restart(500);
}

// ── Message loop ────────────────────────────────────────────────────────────

void Controller::Dispatch(InPacket* p) {
   const uint8_t* m = p->buffer;
   size_t n = p->length;
   switch (p->command) {
      case I2C_SERVER_API_VERSION: ProcessServerAPIVersion(m, n); break;
      case I2C_SERVER_WIFI_CONNECT:
         Log("Wifi Connect Received\n");
         programState_ = State::WIFIInit;
         break;
      case I2C_SERVER_SYSTEM_STATUS_JSON: ProcessSystemStatus(m, n); break;
      case I2C_SERVER_UPDATE_FILENAME_CACHE: ProcessUpdateFilenames(m, n); break;
      case I2C_SERVER_IMAGE_FILENAME: ProcessFilename(m, n); break;
      case I2C_SERVER_IMAGE_JSON: ProcessImage(m, n); break;
      case I2C_SERVER_SSID: ProcessSSID(m, n); break;
      case I2C_SERVER_SSID_PASS: ProcessPassword(m, n); break;
      case I2C_SERVER_RESET: ProcessReset(); break;
      case I2C_SERVER_STATIC_IP: ProcessStaticIP(m, n); break;
      case I2C_SERVER_IP_ADDRESS_ACK: ProcessIPAddressAck(); break;
      case I2C_SERVER_DEVICE_LIST_JSON: ProcessDeviceList(m, n); break;
      case I2C_SERVER_SD_STATUS_CHANGE: ProcessSDStatus(m, n); break;
      case I2C_SERVER_RESCAN_ACK: ProcessRescanAck(m, n); break;
      case I2C_SERVER_UPDATE_FW_REQUEST: ProcessUpgradeFirmwareRequest(m, n); break;
      case I2C_SERVER_UPDATE_FW_DATA: ProcessUpgradeFirmwareData(m, n); break;
      default: Log("Unknown message received: %02X\n", p->command); break;
   }
}

void Controller::ProcessMessages() {
   InPacket* p;
   while ((p = link_.Receive()) != nullptr) {
      Dispatch(p);
      link_.Release(p);
   }
}

void Controller::StateWifiDown(std::unique_lock<std::recursive_mutex>& lock) {
   lastState_ = programState_;
   if (wifiRetryPending_) {
      if (!Elapsed(wifiRetryStart_, kWifiRetryMs)) {
         ProcessMessages();
         return;
      }
      wifiRetryPending_ = false;
   }
   if (wifiSSID_.empty()) {
      platform_.WifiDisconnect();
      Reset();
      programState_ = State::WaitingForSSID;
      return;
   }

   bool openNetwork = wifiPassSet_ && wifiPass_.empty();
   if (openNetwork) {
      LogMessageToServer(LogType::Normal, "Connecting to open WiFi network.");
   } else {
      LogMessageToServer(LogType::Normal, "Connecting to secured WiFi network.");
   }

   std::string ssid = wifiSSID_;
   std::string pass = wifiPass_;
   StaticIp staticIp = staticIp_;
   char ip[sizeof(ipBuffer_)] = {0};

   // The connect blocks for seconds; the web server keeps answering meanwhile
   lock.unlock();
   bool connected = platform_.WifiConnect(ssid, openNetwork ? nullptr : &pass, staticIp,
                                          WIFI_CONNECT_TIMEOUT_MS, ip, sizeof(ip));
   lock.lock();

   std::string detail = connected ? std::string() : platform_.WifiFailureDetail();
   if (!connected && wasConnected_) {
      LogMessageToServer(LogType::Normal, "Failed to reconnect to WiFi, retrying: %s", detail.c_str());
      wifiRetryPending_ = true;
      wifiRetryStart_ = platform_.Millis();
      return;
   }
   if (!connected) {
      Reset();
      LogMessageToServer(LogType::Normal, "Failed to connect to WiFi: %s", detail.c_str());
      programState_ = State::WaitingForSSID;
      return;
   }

   wasConnected_ = true;
   link_.ResetQueue();
   LogMessageToServer(LogType::Normal, "Connected to WiFi.");
   memcpy(ipBuffer_, ip, sizeof(ipBuffer_));
   Log("IP Address: %s\n", ipBuffer_);
   ipAddrState_ = IPAddressState::Sending;

   if (!httpInitialized_) {
      platform_.HttpStart();
      LogMessageToServer(LogType::Debug, "Http server initialized.");
      httpInitialized_ = true;
   }

   platform_.SetLed(true);

   if (!link_.Enqueue(I2C_CLIENT_SUBSCRIBE_STATUS_JSON)) {
      Log("Failed to add subscribe to output queue.\n");
   }
   programState_ = State::Normal;
   LogMessageToServer(LogType::Debug, "System Ready");
}

void Controller::Loop() {
   std::unique_lock<std::recursive_mutex> lock(mutex_);

   // Startup blink
   if (startedBlink_ && Elapsed(blinkStart_, 500)) {
      blinkOn_ = !blinkOn_;
      platform_.SetLed(blinkOn_);
      blinkStart_ = platform_.Millis();
      if (!blinkOn_ && --numberOfBlinks_ <= 0) startedBlink_ = false;
   }

   switch (programState_) {
      case State::WaitForAPIVersion:
         if (programState_ != lastState_ || Elapsed(waitingStart_, I2C_CMD_RETRY_MS)) {
            link_.Enqueue(I2C_CLIENT_API_VERSION, I2C_API_VERSION);
            waitingStart_ = platform_.Millis();
         }
         lastState_ = programState_;
         ProcessMessages();
         break;

      case State::WaitingForSSID:
         if (programState_ != lastState_ || Elapsed(waitingStart_, I2C_CMD_RETRY_MS)) {
            if (!link_.Enqueue(I2C_CLIENT_FETCH_SSID)) Log("Failed to add request for SSID to output queue\n");
            waitingStart_ = platform_.Millis();
         }
         lastState_ = programState_;
         ProcessMessages();
         break;

      case State::WaitingForPassword:
         if (programState_ != lastState_ || Elapsed(waitingStart_, I2C_CMD_RETRY_MS)) {
            if (!link_.Enqueue(I2C_CLIENT_FETCH_SSID_PASS)) Log("Failed to add request for Password to output queue\n");
            waitingStart_ = platform_.Millis();
         }
         lastState_ = programState_;
         ProcessMessages();
         break;

      case State::WaitingForConnect:
         if (programState_ != lastState_) Log("Waiting for Connect\n");
         lastState_ = programState_;
         ProcessMessages();
         break;

      case State::WIFIInit:
         lastState_ = programState_;
         if (wifiSSID_.empty()) {
            programState_ = State::WaitingForSSID;
            break;
         }
         Log("Initializing to WiFi.\n");
         startedBlink_ = false;
         platform_.SetLed(false);
         programState_ = State::WIFIDown;
         break;

      case State::WIFIDown:
         StateWifiDown(lock);
         break;

      case State::Normal:
         lastState_ = programState_;
         ProcessMessages();
         if (programState_ != State::Normal) break;
         if (deviceType_ == DeviceType::ZuluSCSI && ipAddrState_ == IPAddressState::Received &&
             Elapsed(lastStatusMs_, kStatusStaleMs)) {
            Log("No status from the server, subscribing again.\n");
            if (!link_.Enqueue(I2C_CLIENT_SUBSCRIBE_STATUS_JSON)) Log("Failed to add subscribe to output queue.\n");
            lastStatusMs_ = platform_.Millis();
         }
         if (!platform_.WifiLinkUp()) {
            programState_ = State::WIFIDown;
            LogMessageToServer(LogType::Normal, "WiFi connection down.\n");
            platform_.SetLed(false);
            startedBlink_ = false;
         }
         break;

      case State::FirmwareUpgradeI2C:
         lastState_ = programState_;
         ProcessMessages();
         break;

      default:
         lastState_ = State::Unknown;
         Log("Error, unknown state.\n");
         break;
   }

   if (Elapsed(sendIpStart_, 3000)) {
      if (ipAddrState_ == IPAddressState::Sending) {
         Log("Sending ip address %s\n", ipBuffer_);
         link_.Enqueue(I2C_CLIENT_IP_ADDRESS, ipBuffer_);
      }
      sendIpStart_ = platform_.Millis();
   }
}

// ── HTTP ────────────────────────────────────────────────────────────────────

const char* Controller::CgiFilenames(const HttpQuery& query) {
   Log("Filenames CGI requested\n");

   if (deviceType_ == DeviceType::ZuluSCSI) {
      uint8_t reqId = ScsiIdParam(query);
      if (reqId >= kMaxScsiIds) reqId = 0;

      if (filenamesScsiId_[reqId] >= 0 && !filenamesOverflow_) {
         Log("Serving cached filenames for SCSI ID %u\n", reqId);
         filenamesServingId_ = reqId;
         return "/filenames.json";
      }

      // A fetch is already in progress for this exact ID - wait for it.
      if (filenamesActiveId_ == reqId) return "/wait.json";

      if (filenameState_ == FilenameCacheState::Idle || filenameState_ == FilenameCacheState::Overflow) {
         Log("Requesting filenames for SCSI ID %u from ZuluSCSI\n", reqId);
         filenamesActiveId_ = reqId;
         filenamesServingId_ = reqId;
         uint8_t payload[1] = {reqId};
         if (!link_.Enqueue(I2C_CLIENT_FETCH_FILENAMES, payload, 1)) {
            Log("Failed to add fetch filenames to output queue.\n");
         }
      }
      return "/wait.json";
   }

   // ZuluIDE: single-device; serve from cache (slot 0) and trigger background refresh.
   filenamesActiveId_ = 0;
   filenamesServingId_ = 0;
   if (filenameState_ == FilenameCacheState::Full) {
      if (!link_.Enqueue(I2C_CLIENT_FETCH_FILENAMES)) Log("Failed to add fetch filenames to output queue.\n");
   } else if (filenameState_ == FilenameCacheState::Idle) {
      if (!link_.Enqueue(I2C_CLIENT_FETCH_FILENAMES)) Log("Failed to add fetch filenames to output queue.\n");
      filenameState_ = FilenameCacheState::Fetching;
   }

   if (filenameState_ == FilenameCacheState::Start || filenameState_ == FilenameCacheState::Fetching) {
      return "/wait.json";
   }
   if (filenameState_ == FilenameCacheState::Overflow) return "/overflow.json";
   return "/filenames.json";
}

const char* Controller::CgiImages(const HttpQuery& query) {
   if (imageState_ == ImageCacheState::Idle) {
      imageState_ = ImageCacheState::Fetching;
      bool queued;
      if (deviceType_ == DeviceType::ZuluSCSI) {
         uint8_t payload[1] = {ScsiIdParam(query)};
         queued = link_.Enqueue(I2C_CLIENT_FETCH_IMAGES_JSON, payload, 1);
      } else {
         queued = link_.Enqueue(I2C_CLIENT_FETCH_IMAGES_JSON);
      }
      if (!queued) Log("Failed to add fetch images to output queue.\n");
   }
   if (imageState_ == ImageCacheState::Fetching) return "/wait.json";
   return "/images.json";
}

const char* Controller::CgiNextImage(const HttpQuery& query) {
   uint8_t scsiId = ScsiIdParam(query);
   auto requestNext = [&]() {
      bool queued;
      if (deviceType_ == DeviceType::ZuluSCSI) {
         uint8_t payload[1] = {scsiId};
         queued = link_.Enqueue(I2C_CLIENT_FETCH_ITR_IMAGE, payload, 1);
      } else {
         queued = link_.Enqueue(I2C_CLIENT_FETCH_ITR_IMAGE);
      }
      if (!queued) Log("Failed to add iterate image to output queue.\n");
   };

   if (imageState_ == ImageCacheState::Idle) {
      requestNext();
      imageState_ = ImageCacheState::Iterating;
      return "/wait.json";
   } else if (imageState_ == ImageCacheState::Iterating) {
      if (imageQueue_.empty()) return "/wait.json";
      requestNext();
   } else if (imageState_ == ImageCacheState::IteratingFinished) {
      if (imageQueue_.empty()) {
         imageState_ = ImageCacheState::Idle;
         return "/done.json";
      }
   }
   return "/nextImage.json";
}

const char* Controller::CgiImage(const HttpQuery& query) {
   const std::string* raw = FindParam(query, "imageName");
   if (raw == nullptr) return "/error.json";
   std::vector<char> name(raw->begin(), raw->end());
   name.push_back('\0');
   urldecode(name.data());
   uint8_t scsiId = ScsiIdParam(query);

   if (deviceType_ == DeviceType::ZuluSCSI) {
      size_t pathLength = strlen(name.data());
      std::vector<uint8_t> payload(1 + pathLength);
      payload[0] = scsiId;
      memcpy(payload.data() + 1, name.data(), pathLength);
      Log("ZuluSCSI loading image \"%s\" on SCSI ID %u\n", name.data(), scsiId);
      link_.Enqueue(I2C_CLIENT_LOAD_IMAGE, payload.data(), (uint16_t)payload.size());
   } else {
      Log("ZuluIDE setting image to: %s\n", name.data());
      link_.Enqueue(I2C_CLIENT_LOAD_IMAGE, name.data());
   }
   return "/ok.json";
}

const char* Controller::CgiEject(const HttpQuery& query) {
   if (deviceType_ == DeviceType::ZuluSCSI) {
      uint8_t payload[1] = {ScsiIdParam(query)};
      Log("ZuluSCSI ejecting SCSI ID %u\n", payload[0]);
      link_.Enqueue(I2C_CLIENT_EJECT_IMAGE, payload, 1);
   } else {
      link_.Enqueue(I2C_CLIENT_EJECT_IMAGE);
   }
   return "/ok.json";
}

const char* Controller::CgiInsertMedia(const HttpQuery& query) {
   uint8_t payload[1] = {ScsiIdParam(query)};
   Log("ZuluSCSI inserting media on SCSI ID %u\n", payload[0]);
   link_.Enqueue(I2C_CLIENT_INSERT_MEDIA, payload, 1);
   return "/ok.json";
}

const char* Controller::CgiDeviceList(const HttpQuery&) {
   link_.Enqueue(I2C_CLIENT_FETCH_DEVICE_LIST);
   return "/devicelist.json";
}

// The Pico build's fs_open_custom() for the JSON files; false = 404.
bool Controller::ServeFile(const char* name, HttpResponse* response) {
   response->status = 200;
   response->contentType = "application/json";
   if (strcmp(name, "/status.json") == 0) {
      // Inject sdPresent into the ZuluSCSI status JSON by stripping the
      // trailing '}' and appending the field before closing.
      const std::string& s = currentStatus_;
      if (!s.empty() && s.back() == '}') {
         response->body = s.substr(0, s.size() - 1) + ",\"sdPresent\":" + (sdPresent_ ? "true" : "false") + "}";
      } else {
         response->body = std::string("{\"sdPresent\":") + (sdPresent_ ? "true" : "false") + "}";
      }
   } else if (strcmp(name, "/images.json") == 0) {
      response->body = imageJson_;
   } else if (strcmp(name, "/ok.json") == 0) {
      response->body = "{\"status\": \"ok\"}";
   } else if (strcmp(name, "/wait.json") == 0) {
      response->body = "{\"status\": \"wait\"}";
   } else if (strcmp(name, "/overflow.json") == 0) {
      response->body = "{\"status\": \"overflow\"}";
   } else if (strcmp(name, "/done.json") == 0) {
      response->body = "{\"status\": \"done\"}";
   } else if (strcmp(name, "/error.json") == 0) {
      response->body = "{\"status\": \"error\"}";
   } else if (strcmp(name, "/filenames.json") == 0) {
      if (filenamesServingId_ >= kMaxScsiIds || filenamesScsiId_[filenamesServingId_] < 0) return false;
      response->body = filenamesJson_.data() + filenamesScsiId_[filenamesServingId_];
   } else if (strcmp(name, "/nextImage.json") == 0) {
      if (imageQueue_.empty()) return false;
      response->body = imageQueue_.front();
      imageQueue_.pop_front();
   } else if (strcmp(name, "/version.json") == 0) {
      response->body = versionJson_;
   } else if (strcmp(name, "/devicelist.json") == 0) {
      response->body = deviceListJson_;
   } else {
      return false;
   }
   return true;
}

bool Controller::Http(const std::string& path, const HttpQuery& query, HttpResponse* response) {
   std::lock_guard<std::recursive_mutex> guard(mutex_);
   const char* file = nullptr;
   if (path == "/version") file = "/version.json";
   else if (path == "/status") file = "/status.json";
   else if (path == "/filenames") file = CgiFilenames(query);
   else if (path == "/images") file = CgiImages(query);
   else if (path == "/image") file = CgiImage(query);
   else if (path == "/eject") file = CgiEject(query);
   else if (path == "/nextImage") file = CgiNextImage(query);
   else if (path == "/insertMedia") file = CgiInsertMedia(query);
   else if (path == "/deviceList") file = CgiDeviceList(query);
   else file = path.c_str();
   return ServeFile(file, response);
}

bool Controller::RescanRequest(uint32_t* ticket, std::string* error) {
   std::lock_guard<std::recursive_mutex> guard(mutex_);
   if (deviceType_ != DeviceType::ZuluSCSI) {
      *error = "rescan needs a ZuluSCSI";
      return false;
   }
   if (programState_ != State::Normal) {
      *error = "not connected to the ZuluSCSI";
      return false;
   }
   if (!link_.Enqueue(I2C_CLIENT_RESCAN_SD_CARD)) {
      *error = "output queue full";
      return false;
   }
   *ticket = ++rescanTicket_;
   Log("Requesting an SD card rescan\n");
   return true;
}

bool Controller::RescanAck(uint32_t ticket, HttpResponse* response) {
   std::lock_guard<std::recursive_mutex> guard(mutex_);
   if (rescanAckedTicket_ < ticket) return false;
   char body[96];
   snprintf(body, sizeof(body), "{\"status\": \"ok\", \"generation\": %u, \"result\": %u}",
            (unsigned)rescanGeneration_, (unsigned)rescanResult_);
   response->status = 200;
   response->contentType = "application/json";
   response->body = body;
   return true;
}

}  // namespace zc
