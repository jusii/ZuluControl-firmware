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

// The controller: the Pico build's main loop, message handlers, caches and
// HTTP CGI logic (src/main.cpp), behind a small platform interface so the
// same code runs on the board and in the host unit tests. The web pages and
// the JSON it serves are byte for byte those of the Pico build.

#pragma once

#include <cstdarg>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <vector>

#include "zc_fwimage.h"
#include "zc_link.h"

namespace zc {

struct StaticIp {
   bool set = false;
   uint32_t ip = 0, netmask = 0, gateway = 0;  // Network byte order, as lwIP
};

class ControllerPlatform {
public:
   virtual ~ControllerPlatform() = default;
   virtual uint32_t Millis() = 0;
   virtual void SleepMs(uint32_t ms) = 0;
   // Console only; never sent to the server
   virtual void VLog(const char* format, va_list args) = 0;
   // Joins the network, or keeps the current association when it already
   // matches. pass == nullptr is an open network. Blocks up to timeoutMs.
   virtual bool WifiConnect(const std::string& ssid, const std::string* pass, const StaticIp& staticIp,
                            uint32_t timeoutMs, char* ipOut, size_t ipOutLength) = 0;
   // Why the last WifiConnect failed, without network names (for the server log)
   virtual std::string WifiFailureDetail() = 0;
   virtual void WifiDisconnect() = 0;
   virtual bool WifiLinkUp() = 0;
   virtual void HttpStart() = 0;
   virtual void SetLed(bool on) = 0;
   // The running image works (it reached the server and the network)
   virtual void MarkFirmwareGood() = 0;
   virtual void Restart(uint32_t delayMs) = 0;
   virtual FirmwareSink* Firmware() = 0;
};

enum class State {
   Unknown,
   WaitForAPIVersion,
   WaitingForSSID,
   WaitingForPassword,
   WaitingForConnect,
   WIFIInit,
   WIFIDown,
   FirmwareUpgradeI2C,
   Normal
};

enum class DeviceType { Unknown, ZuluIDE, ZuluSCSI };

struct HttpQuery {
   std::vector<std::pair<std::string, std::string>> params;  // Raw, as in the URL
};

struct HttpResponse {
   int status = 200;
   const char* contentType = "application/json";
   std::string body;
};

class Controller {
public:
   Controller(SlaveLink& link, ControllerPlatform& platform, const char* fwVersion);

   void Start();
   // One pass of the main loop
   void Loop();

   // A CGI route of the Pico build (/version, /status, /filenames, /images,
   // /image, /eject, /nextImage, /insertMedia, /deviceList) or one of the
   // JSON files they name. Returns false for an unknown path.
   bool Http(const std::string& path, const HttpQuery& query, HttpResponse* response);

   // /rescan: queues the request; then poll RescanAck until it returns true
   // or the caller gives up.
   bool RescanRequest(uint32_t* ticket, std::string* error);
   bool RescanAck(uint32_t ticket, HttpResponse* response);

   State GetState();
   DeviceType GetDeviceType();
   // JSON members (no braces) describing the handshake, for /health
   std::string HealthFields();

private:
   enum class FilenameCacheState { Idle, Start, Fetching, Full, Overflow };
   enum class ImageCacheState { Idle, Fetching, Full, Iterating, IteratingFinished };
   enum class IPAddressState { Init, Sending, Received };
   enum class LogType { Normal, Debug };

   void Log(const char* format, ...) __attribute__((format(printf, 2, 3)));
   void LogMessageToServer(LogType type, const char* format, ...) __attribute__((format(printf, 3, 4)));
   bool Elapsed(uint32_t start, uint32_t ms);
   void Reset();
   void ProcessMessages();
   void Dispatch(InPacket* packet);

   void ProcessServerAPIVersion(const uint8_t* message, size_t length);
   void ProcessSystemStatus(const uint8_t* message, size_t length);
   void ProcessUpdateFilenames(const uint8_t* message, size_t length);
   void ProcessFilename(const uint8_t* message, size_t length);
   void ProcessImage(const uint8_t* message, size_t length);
   bool CredentialsExpected();
   void ProcessSSID(const uint8_t* message, size_t length);
   void ProcessPassword(const uint8_t* message, size_t length);
   void ProcessReset();
   void ProcessStaticIP(const uint8_t* message, size_t length);
   void ProcessIPAddressAck();
   void ProcessDeviceList(const uint8_t* message, size_t length);
   void ProcessSDStatus(const uint8_t* message, size_t length);
   void ProcessRescanAck(const uint8_t* message, size_t length);
   void ProcessUpgradeFirmwareRequest(const uint8_t* message, size_t length);
   void ProcessUpgradeFirmwareData(const uint8_t* message, size_t length);
   void CommitStagedChunk();
   void FinishUpgrade();

   void RebuildImageJson();
   bool ServeFile(const char* name, HttpResponse* response);
   const char* CgiFilenames(const HttpQuery& query);
   const char* CgiImages(const HttpQuery& query);
   const char* CgiNextImage(const HttpQuery& query);
   const char* CgiImage(const HttpQuery& query);
   const char* CgiEject(const HttpQuery& query);
   const char* CgiInsertMedia(const HttpQuery& query);
   const char* CgiDeviceList(const HttpQuery& query);

   void StateWifiDown(std::unique_lock<std::recursive_mutex>& lock);

   SlaveLink& link_;
   ControllerPlatform& platform_;
   std::recursive_mutex mutex_;
   const char* fwVersion_;

   State programState_ = State::WaitForAPIVersion;
   State lastState_ = State::Unknown;
   DeviceType deviceType_ = DeviceType::Unknown;
   bool sdPresent_ = false;

   // Filename cache, as the Pico build
   std::vector<char> filenamesJson_;
   static const int kMaxScsiIds = 16;
   int filenamesScsiId_[kMaxScsiIds];  // Offset into filenamesJson_, -1 = not cached
   size_t filenamesWrite_ = 0;
   size_t filenamesIdStart_ = 0;
   bool filenamesOverflow_ = false;
   uint8_t filenamesActiveId_ = 0xFF;
   uint8_t filenamesServingId_ = 0xFF;
   FilenameCacheState filenameState_ = FilenameCacheState::Idle;

   ImageCacheState imageState_ = ImageCacheState::Idle;
   std::deque<std::string> imageQueue_;
   std::vector<std::string> images_;
   std::string imageJson_;

   std::string deviceListJson_;

   IPAddressState ipAddrState_ = IPAddressState::Init;
   StaticIp staticIp_;
   char ipBuffer_[32] = {0};

   std::string versionJson_;
   std::string currentStatus_;
   static const uint32_t kStatusStaleMs = 10000;
   uint32_t lastStatusMs_ = 0;

   std::string wifiPass_;
   bool wifiPassSet_ = false;
   std::string wifiSSID_;
   std::string serverAPIVersion_;

   bool httpInitialized_ = false;
   // After a connection is lost, the reconnect is retried in place: the
   // server is past its handshake and would not send the credentials again.
   bool wasConnected_ = false;
   bool wifiRetryPending_ = false;
   uint32_t wifiRetryStart_ = 0;
   static const uint32_t kWifiRetryMs = 5000;
   bool firmwareMarkedGood_ = false;
   bool startedBlink_ = true;
   bool blinkOn_ = false;
   int numberOfBlinks_ = 3;
   uint32_t blinkStart_ = 0;
   uint32_t sendIpStart_ = 0;
   uint32_t waitingStart_ = 0;

   // Firmware upgrade over I2C: a chunk is staged until the next one shows
   // the server accepted its ack, as on the Pico.
   FirmwareStream fwStream_;
   std::vector<uint8_t> fwStaged_;
   bool fwStagedValid_ = false;
   uint32_t fwChunks_ = 0;

   // Rescan requests
   uint32_t rescanTicket_ = 0;
   uint32_t rescanAckedTicket_ = 0;
   uint16_t rescanGeneration_ = 0;
   uint8_t rescanResult_ = 0;
};

uint32_t Crc32(const uint8_t* data, size_t length);
// Parses a dotted quad into network byte order; false if it is not one
bool ParseIPv4(const char* text, uint32_t* out);

}  // namespace zc
