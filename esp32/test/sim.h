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

// The simulated bench: a virtual clock that runs SPEED times faster than
// real time, the I2C bus between the master and the slave link, and the
// ZuluSCSI master ported from lib/ZuluSCSI_WebUI_RP2MCU (ZuluSCSI-firmware
// amix/rescan-webui), with a small device model behind it.

#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <vector>

#include "zc_link.h"

namespace sim {

// Virtual milliseconds since the start of the test
uint32_t Now();
void Sleep(uint32_t ms);
void SleepUs(uint32_t us);

// What a slave does to a byte stream, as the ESP glue: the receive callback
// gets each write transaction whole, or several merged when the interrupt
// came late.
struct Bus {
   zc::SlaveLink* link = nullptr;
   std::atomic<bool> slavePresent{true};
   bool mergeWrites = false;  // Deliver each poll's writes together, as after a late interrupt
   std::vector<uint8_t> held;
   std::atomic<uint32_t> protocolErrors{0};
   std::atomic<uint32_t> writes{0}, reads{0};
   std::mutex mutex;

   // Returns false when no slave acks the address
   bool Write(const uint8_t* data, size_t length);
   // Returns the number of bytes read, 0 when no slave acks
   size_t Read(uint8_t* out, size_t length);
   void Flush();
   // The late interrupt finally runs: what one master poll wrote arrives at once
   void EndBurst();
};

struct Device {
   uint8_t id;
   std::string type;
   std::string image;
   bool ejected;
   std::vector<std::string> images;
};

class ZuluMaster {
public:
   explicit ZuluMaster(Bus& bus);

   // zuluscsi.ini [WebUI]
   std::string ssid = "TestNetwork";
   std::string pass = "TestPassword";
   std::string staticIp, netmask, gateway;
   bool rescanSupported = true;     // false: the server before amix/rescan-webui
   bool redetectSupported = true;   // false: stock, the single probe at boot only and no WebUI after a miss

   std::vector<Device> devices;
   bool sdReady = true;
   uint16_t rescanGeneration = 0;
   uint8_t rescanResult = 0;
   bool rescanRequested = false;
   std::vector<std::string> log;
   std::string lastIp;

   // platform init: webuiI2CDetectClient(); zuluscsi_setup: firmware file,
   // then zuluWebUIInit()
   void Boot(const std::vector<uint8_t>* firmwareFile = nullptr);
   void Task();             // zuluWebUITask()
   void RescanPoll();       // The deferred rescan of the main loop
   bool Running();
   bool Subscribed();
   // The server forgets the subscription (as the Pico saw after an MSC cycle)
   void DropSubscription();
   // The JSON the next status update carries
   std::string StatusJson();
   bool FirmwareFileRemoved() const { return firmwareFileRemoved_; }
   std::mutex mutex;        // Held by the master thread around Task()

private:
   enum class State { Disabled, Searching, SendReset, SendAPIVer, WaitAPIVer, SendSSID, SendPassword,
                      SendStaticIP, SendConnect, WaitIP, Running };

   void Log(const std::string& line);
   bool Elapsed(uint32_t start, uint32_t period);
   void DetectClient();
   bool Send(uint8_t command, const uint8_t* payload = nullptr, uint16_t length = 0);
   bool Send(uint8_t command, const char* text);
   bool Receive(uint8_t* cmd, uint8_t* payload, uint16_t* length);
   void SendStatusJson();
   std::string BuildStatusJson();
   void SendDeviceListJson();
   void SendFilenamesForDevice(uint8_t id);
   void SendAllFilenames();
   void SendImagesJson(uint8_t id);
   void HandleClientMessage(uint8_t cmd, const uint8_t* payload, uint16_t length);
   Device* Find(uint8_t id);
   void UpgradeFirmware(const std::vector<uint8_t>& file);
   bool ReadFwUpgradeAck(uint16_t* length, uint32_t* crc, uint32_t timeoutMs);
   void SendFwUpgradeRequest(uint8_t request);

   Bus& bus_;
   bool i2cRunning_ = false;   // g_wire begun
   bool i2cClaimed_ = false;   // g_i2c_claimed
   bool webuiPresent_ = false;
   State state_ = State::Disabled;
   bool enabled_ = false;
   bool subscribed_ = false;
   uint32_t lastPollMs_ = 0, lastStatusMs_ = 0, waitStartMs_ = 0, lastDetectMs_ = 0;
   bool firmwareFileRemoved_ = false;
};

}  // namespace sim
