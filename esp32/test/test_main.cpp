/**
 * ZuluControl-firmware ESP32 port: host tests
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * https://www.gnu.org/licenses/gpl-3.0.html
 **/

// The slave link and the firmware stream on their own, then the whole
// controller against the ported ZuluSCSI master over the simulated bus.
//
//   make            run all tests
//   ./zc_test --uf2 build/zulucontrol.uf2 --bin build/zulucontrol.bin
//                   also decode a real UF2 and push it over the bus

#include <atomic>
#include <condition_variable>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <functional>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include "sim.h"
#include "zc_controller.h"
#include "zc_fwimage.h"
#include "zc_link.h"
#include "zc_protocol.h"

static int g_failures = 0;
static int g_checks = 0;

#define CHECK(cond)                                                              \
   do {                                                                          \
      g_checks++;                                                                \
      if (!(cond)) {                                                             \
         g_failures++;                                                           \
         fprintf(stderr, "  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);       \
      }                                                                          \
   } while (0)

// ── Helpers ─────────────────────────────────────────────────────────────────

static std::vector<uint8_t> FakeImage(size_t size, uint32_t seed) {
   std::mt19937 rng(seed);
   std::vector<uint8_t> image(size);
   for (auto& b : image) b = (uint8_t)rng();
   image[0] = ZC_ESP_IMAGE_MAGIC;
   image[12] = zc::kEspChipId & 0xFF;
   image[13] = zc::kEspChipId >> 8;
   return image;
}

static void Put32(std::vector<uint8_t>& v, size_t at, uint32_t x) {
   for (int i = 0; i < 4; i++) v[at + i] = (uint8_t)(x >> (8 * i));
}

// The layout esptool's UF2Writer writes (MD5 part included, zeroed here)
static std::vector<uint8_t> MakeUf2(const std::vector<uint8_t>& image, uint32_t address, uint32_t family) {
   const size_t chunk = 476 - 24;
   size_t blocks = (image.size() + chunk - 1) / chunk;
   std::vector<uint8_t> out;
   for (size_t i = 0; i < blocks; i++) {
      size_t len = std::min(chunk, image.size() - i * chunk);
      std::vector<uint8_t> b(512, 0);
      Put32(b, 0, ZC_UF2_MAGIC_START0);
      Put32(b, 4, ZC_UF2_MAGIC_START1);
      Put32(b, 8, ZC_UF2_FLAG_FAMILY_ID | 0x4000);
      Put32(b, 12, address + (uint32_t)(i * chunk));
      Put32(b, 16, (uint32_t)len);
      Put32(b, 20, (uint32_t)i);
      Put32(b, 24, (uint32_t)blocks);
      Put32(b, 28, family);
      memcpy(b.data() + 32, image.data() + i * chunk, len);
      Put32(b, 508, ZC_UF2_MAGIC_END);
      out.insert(out.end(), b.begin(), b.end());
   }
   return out;
}

class BufferSink : public zc::FirmwareSink {
public:
   std::vector<uint8_t> data;
   bool open = false, finished = false, aborted = false, verifyOk = true;
   int begins = 0;
   bool Begin() override {
      begins++;
      data.clear();
      open = true;
      finished = aborted = false;
      return true;
   }
   bool Write(const uint8_t* d, size_t n) override {
      if (!open) return false;
      data.insert(data.end(), d, d + n);
      return true;
   }
   bool Finish() override {
      open = false;
      finished = verifyOk;
      return verifyOk;
   }
   void Abort() override {
      open = false;
      aborted = true;
   }
};

static std::vector<uint8_t> ReadFile(const char* path) {
   std::ifstream f(path, std::ios::binary);
   return std::vector<uint8_t>((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
}

// ── Link ────────────────────────────────────────────────────────────────────

static std::vector<uint8_t> Msg(uint8_t cmd, const std::vector<uint8_t>& payload) {
   std::vector<uint8_t> m = {cmd, (uint8_t)(payload.size() >> 8), (uint8_t)payload.size()};
   m.insert(m.end(), payload.begin(), payload.end());
   return m;
}

static void TestLink() {
   printf("link: framing, pools, replies\n");
   zc::SlaveLink* link = new zc::SlaveLink();
   link->Init();
   uint8_t out[8];

   // NOOP when nothing is queued
   CHECK(link->OnRequest(out) == 3 && out[0] == 0 && out[1] == 0 && out[2] == 0);

   // Header, then 8-byte bursts, then NOOP
   std::vector<uint8_t> payload(20);
   for (int i = 0; i < 20; i++) payload[i] = (uint8_t)i;
   CHECK(link->Enqueue(0x11, payload.data(), 20));
   CHECK(link->Enqueue(0x12));
   CHECK(link->OnRequest(out) == 3 && out[0] == 0x11 && out[1] == 0 && out[2] == 20);
   CHECK(link->OnRequest(out) == 8 && out[0] == 0 && out[7] == 7);
   CHECK(link->OnRequest(out) == 8 && out[0] == 8);
   CHECK(link->OnRequest(out) == 4 && out[0] == 16 && out[3] == 19);
   CHECK(link->OnRequest(out) == 3 && out[0] == 0x12 && out[2] == 0);
   CHECK(link->OnRequest(out) == 3 && out[0] == 0);

   // Messages in arbitrary pieces, several in one write
   std::vector<uint8_t> stream;
   std::vector<std::vector<uint8_t>> sent;
   for (int i = 0; i < 10; i++) {
      std::vector<uint8_t> p(i * 37 % 300);
      for (size_t k = 0; k < p.size(); k++) p[k] = (uint8_t)(k + i);
      sent.push_back(p);
      auto m = Msg((uint8_t)(0x20 + i), p);
      stream.insert(stream.end(), m.begin(), m.end());
   }
   std::mt19937 rng(1);
   size_t at = 0;
   while (at < stream.size()) {
      size_t n = std::min<size_t>(1 + rng() % 40, stream.size() - at);
      link->OnReceive(stream.data() + at, n);
      at += n;
   }
   for (int i = 0; i < 10; i++) {
      zc::InPacket* p = link->Receive();
      CHECK(p != nullptr);
      if (!p) break;
      CHECK(p->command == 0x20 + i);
      CHECK(p->length == sent[i].size());
      CHECK(memcmp(p->buffer, sent[i].data(), sent[i].size()) == 0);
      CHECK(p->buffer[p->length] == 0);
      link->Release(p);
   }
   CHECK(link->Receive() == nullptr);

   // A message longer than MAX_MSG_SIZE is consumed but never delivered
   std::vector<uint8_t> big(3000, 0xAB);
   auto bigMsg = Msg(0x30, big);
   link->OnReceive(bigMsg.data(), bigMsg.size());
   auto small = Msg(0x31, {1, 2, 3});
   link->OnReceive(small.data(), small.size());
   zc::InPacket* p = link->Receive();
   CHECK(p && p->command == 0x31 && p->length == 3);
   if (p) link->Release(p);
   CHECK(link->Stats().messagesOversize == 1);

   // A write left incomplete is discarded at the next read
   auto partial = Msg(0x40, {1, 2, 3, 4, 5});
   link->OnReceive(partial.data(), 4);
   link->OnRequest(out);
   link->OnReceive(small.data(), small.size());
   p = link->Receive();
   CHECK(p && p->command == 0x31);
   if (p) link->Release(p);
   CHECK(link->Stats().messagesAbandoned == 1);

   // Out of buffers: later messages are dropped, the stream stays in step
   for (int i = 0; i < INPUT_BUFFER_COUNT + 5; i++) {
      auto m = Msg((uint8_t)i, {(uint8_t)i, 9});
      link->OnReceive(m.data(), m.size());
   }
   int delivered = 0;
   while ((p = link->Receive()) != nullptr) {
      CHECK(p->command == delivered && p->length == 2);
      delivered++;
      link->Release(p);
   }
   CHECK(delivered == INPUT_BUFFER_COUNT);
   CHECK(link->Stats().messagesDropped == 5);
   link->OnReceive(small.data(), small.size());
   p = link->Receive();
   CHECK(p && p->command == 0x31);
   if (p) link->Release(p);

   // A queue reset keeps the packet whose header is out
   link->Enqueue(0x51, payload.data(), 20);
   link->Enqueue(0x52);
   CHECK(link->OnRequest(out) == 3 && out[0] == 0x51);
   link->ResetQueue();
   link->Enqueue(0x53);
   CHECK(link->OnRequest(out) == 8);
   CHECK(link->OnRequest(out) == 8);
   CHECK(link->OnRequest(out) == 4);
   CHECK(link->OnRequest(out) == 3 && out[0] == 0x53);
   CHECK(link->OnRequest(out) == 3 && out[0] == 0);

   // The server takes at most 512 payload bytes
   std::vector<uint8_t> huge(700, 1);
   link->Enqueue(0x60, huge.data(), 700);
   CHECK(link->OnRequest(out) == 3 && out[1] == 0x02 && out[2] == 0x00);
   CHECK(link->Stats().payloadsTruncated == 1);
   delete link;
}

// ── Firmware stream ─────────────────────────────────────────────────────────

static bool FeedAll(zc::FirmwareStream& s, const std::vector<uint8_t>& data, uint32_t seed) {
   std::mt19937 rng(seed);
   size_t at = 0;
   while (at < data.size()) {
      size_t n = std::min<size_t>(1 + rng() % 3000, data.size() - at);
      if (!s.Feed(data.data() + at, n)) return false;
      at += n;
   }
   return true;
}

static void TestFirmwareStream() {
   printf("firmware stream: UF2 and raw images\n");
   auto image = FakeImage(100000, 7);
   BufferSink sink;

   zc::FirmwareStream s;
   s.Start(&sink);
   CHECK(FeedAll(s, MakeUf2(image, 0x20000, zc::kUf2Family), 2));
   CHECK(s.Finish());
   CHECK(sink.finished && sink.data == image);

   s.Start(&sink);
   CHECK(FeedAll(s, image, 3));
   CHECK(s.Finish() && sink.data == image);

   auto rp2040 = MakeUf2(image, 0x10000000, 0xE48BFF56);
   CHECK(zc::FirmwareStream::Probe(rp2040.data(), 512) != nullptr);
   s.Start(&sink);
   CHECK(!FeedAll(s, rp2040, 4));
   CHECK(sink.aborted && s.Failed());

   auto otherChip = image;
   otherChip[12] = zc::kEspChipId == 0x05 ? 0x09 : 0x05;
   CHECK(zc::FirmwareStream::Probe(otherChip.data(), 32) != nullptr);
   uint32_t otherFamily = zc::kUf2Family == 0xD42BA06Cu ? 0xC47E5767u : 0xD42BA06Cu;
   auto otherUf2 = MakeUf2(otherChip, 0x20000, otherFamily);
   CHECK(zc::FirmwareStream::Probe(otherUf2.data(), 512) != nullptr);
   const char text[] = "not an image at all, just some text";
   CHECK(zc::FirmwareStream::Probe((const uint8_t*)text, sizeof(text)) != nullptr);

   auto uf2 = MakeUf2(image, 0x20000, zc::kUf2Family);
   auto mixed = uf2;
   Put32(mixed, 512 + 28, otherFamily);
   s.Start(&sink);
   CHECK(!FeedAll(s, mixed, 9));
   auto swapped = uf2;
   std::swap_ranges(swapped.begin() + 512 * 3, swapped.begin() + 512 * 4, swapped.begin() + 512 * 5);
   s.Start(&sink);
   CHECK(!FeedAll(s, swapped, 5));

   s.Start(&sink);
   std::vector<uint8_t> cut(uf2.begin(), uf2.end() - 512);
   CHECK(FeedAll(s, cut, 6));
   CHECK(!s.Finish());

   s.Start(&sink);
   auto extra = uf2;
   extra.insert(extra.end(), uf2.begin(), uf2.begin() + 512);
   CHECK(!FeedAll(s, extra, 7));

   sink.verifyOk = false;
   s.Start(&sink);
   CHECK(FeedAll(s, uf2, 8));
   CHECK(!s.Finish());
   sink.verifyOk = true;
}

// ── Controller against the master ───────────────────────────────────────────

class FakePlatform : public zc::ControllerPlatform {
public:
   std::mutex mutex;
   std::vector<std::string> log;
   std::atomic<int> connects{0};
   std::atomic<bool> linkUp{false}, httpStarted{false}, firmwareGood{false}, restartRequested{false};
   std::atomic<bool> failConnect{false};
   std::string lastSsid, lastPass;
   bool lastOpen = false;
   zc::StaticIp lastStatic;
   BufferSink sink;

   uint32_t Millis() override { return sim::Now(); }
   void SleepMs(uint32_t ms) override { sim::Sleep(ms ? ms : 1); }
   void VLog(const char* format, va_list args) override {
      char line[600];
      vsnprintf(line, sizeof(line), format, args);
      std::lock_guard<std::mutex> guard(mutex);
      log.push_back(line);
   }
   bool WifiConnect(const std::string& ssid, const std::string* pass, const zc::StaticIp& staticIp, uint32_t,
                    char* ipOut, size_t ipOutLength) override {
      connects++;
      {
         std::lock_guard<std::mutex> guard(mutex);
         lastSsid = ssid;
         lastPass = pass ? *pass : "";
         lastOpen = pass == nullptr;
         lastStatic = staticIp;
      }
      sim::Sleep(50);
      if (failConnect) return false;
      linkUp = true;
      snprintf(ipOut, ipOutLength, "192.0.2.10");
      return true;
   }
   std::string WifiFailureDetail() override { return "no answer; network seen at -50 dBm"; }
   void WifiDisconnect() override { linkUp = false; }
   bool WifiLinkUp() override { return linkUp; }
   void HttpStart() override { httpStarted = true; }
   void SetLed(bool) override {}
   void MarkFirmwareGood() override { firmwareGood = true; }
   void Restart(uint32_t) override { restartRequested = true; }
   zc::FirmwareSink* Firmware() override { return &sink; }

   bool Logged(const char* text) {
      std::lock_guard<std::mutex> guard(mutex);
      for (auto& l : log) {
         if (l.find(text) != std::string::npos) return true;
      }
      return false;
   }
};

struct Bench {
   zc::SlaveLink* link = new zc::SlaveLink();
   sim::Bus bus;
   sim::ZuluMaster master{bus};
   FakePlatform platform;
   zc::Controller* controller = nullptr;
   std::atomic<bool> stop{false};
   std::atomic<bool> masterPaused{false};
   std::mutex wakeMutex;
   std::condition_variable wake;
   std::thread controllerThread, masterThread;

   static void Notify(void* ctx) {
      Bench* b = (Bench*)ctx;
      b->wake.notify_one();
   }

   Bench() {
      link->Init(&Notify, this);
      bus.link = link;
      master.devices = {
         {3, "CDROM", "CD3.iso", false, {"CD3.iso", "CD3-b.iso"}},
         {4, "Removable", "RE40_tzpt.img", false, {"RE40_tzpt.img"}},
         {5, "Removable", "RE50_tz64k.img", false, {"RE50_tz64k.img", "RE50_other.img"}},
      };
      controller = new zc::Controller(*link, platform, "Oct 19 2026 test");
   }

   void Start(bool slavePresent = true, const std::vector<uint8_t>* firmware = nullptr) {
      controller->Start();
      controllerThread = std::thread([this] {
         while (!stop) {
            controller->Loop();
            std::unique_lock<std::mutex> lock(wakeMutex);
            wake.wait_for(lock, std::chrono::microseconds(200));  // 2 virtual ms
         }
      });
      bus.slavePresent = slavePresent;
      master.Boot(firmware);
      masterThread = std::thread([this] {
         while (!stop) {
            if (!masterPaused) {
               master.Task();
               master.RescanPoll();
               if (bus.mergeWrites) bus.EndBurst();
            }
            sim::Sleep(1);
         }
      });
   }

   ~Bench() {
      stop = true;
      if (masterThread.joinable()) masterThread.join();
      if (controllerThread.joinable()) controllerThread.join();
      delete controller;
      delete link;
   }

   zc::HttpResponse Get(const std::string& path, const zc::HttpQuery& query = {}) {
      zc::HttpResponse r;
      if (!controller->Http(path, query, &r)) r.status = 404;
      return r;
   }

   std::string ExpectedStatus() {
      std::string s = master.StatusJson();
      return s.substr(0, s.size() - 1) + ",\"sdPresent\":true}";
   }

   bool WaitFor(std::function<bool()> cond, uint32_t timeoutMs) {
      uint32_t start = sim::Now();
      while (!cond()) {
         if (sim::Now() - start > timeoutMs) return false;
         sim::Sleep(5);
      }
      return true;
   }

   bool StatusIsCurrent() { return Get("/status").body == ExpectedStatus(); }
};

static zc::HttpQuery Q(std::initializer_list<std::pair<std::string, std::string>> params) {
   zc::HttpQuery q;
   for (auto& p : params) q.params.push_back(p);
   return q;
}

static void TestHandshake(bool merge) {
   printf("controller: handshake, status, media control%s\n", merge ? " (late interrupts: writes merged)" : "");
   Bench b;
   b.bus.mergeWrites = merge;
   // Long image names: the status JSON is longer than the master's 256-byte Wire buffer
   b.master.devices[0].image = "CD3-a-rather-long-image-name-for-the-tests-0123456.iso";
   b.master.devices[1].image = "RE40-another-long-image-name-for-the-tests-01234.img";
   uint32_t t0 = sim::Now();
   b.Start();

   CHECK(b.WaitFor([&] { return b.master.Running() && b.controller->GetState() == zc::State::Normal; }, 10000));
   CHECK(b.WaitFor([&] { return b.StatusIsCurrent(); }, 5000));
   printf("  /status populated %u ms after the server's boot\n", sim::Now() - t0);
   CHECK(b.master.StatusJson().size() > 253);
   CHECK(b.WaitFor([&] { return b.platform.httpStarted && b.platform.firmwareGood; }, 1000));
   CHECK(b.platform.lastSsid == "TestNetwork" && b.platform.lastPass == "TestPassword" && !b.platform.lastOpen);
   CHECK(b.master.lastIp == "192.0.2.10");
   CHECK(b.master.Subscribed());

   std::string version = b.Get("/version").body;
#if CONFIG_IDF_TARGET_ESP32C3
   CHECK(version.find("\"clientPlatform\":\"esp32c3\"") != std::string::npos);
#else
   CHECK(version.find("\"clientPlatform\":\"esp32s3\"") != std::string::npos);
#endif
   CHECK(version.find("\"serverAPIVersion\":\"5.0.0 ZuluSCSI\"") != std::string::npos);
   CHECK(version.find("\"deviceType\":\"ZuluSCSI\"") != std::string::npos);
   CHECK(version.find("message") == std::string::npos);

   // Credentials never reach the console log
   for (auto& line : b.platform.log) {
      CHECK(line.find("TestNetwork") == std::string::npos && line.find("TestPassword") == std::string::npos);
   }

   // Eject, insert, load
   CHECK(b.Get("/eject", Q({{"scsiId", "3"}})).body == "{\"status\": \"ok\"}");
   CHECK(b.WaitFor([&] { return b.Get("/status").body.find("\"id\":3,\"type\":\"CDROM\",\"image\":\"CD3-a-rather") !=
                                std::string::npos &&
                            b.StatusIsCurrent() && b.master.StatusJson().find("\"ejected\":true") != std::string::npos; },
                   3000));
   b.Get("/insertMedia", Q({{"scsiId", "3"}}));
   CHECK(b.WaitFor([&] { return b.StatusIsCurrent() && b.master.StatusJson().find("\"ejected\":true") == std::string::npos; }, 3000));
   b.Get("/image", Q({{"scsiId", "5"}, {"imageName", "%2FRE50_other.img"}}));
   CHECK(b.WaitFor([&] { return b.StatusIsCurrent() && b.master.StatusJson().find("\"image\":\"RE50_other.img\"") != std::string::npos; }, 3000));

   // Filenames: pushed at subscribe, served from the cache
   auto f = b.Get("/filenames", Q({{"scsiId", "3"}}));
   CHECK(f.body == "{\"filenames\":[\"/CD3.iso\",\"/CD3-b.iso\"]}");
   f = b.Get("/filenames", Q({{"scsiId", "5"}}));
   CHECK(f.body == "{\"filenames\":[\"/RE50_tz64k.img\",\"/RE50_other.img\"]}");

   // Images JSON on request
   CHECK(b.Get("/images", Q({{"scsiId", "5"}})).body == "{\"status\": \"wait\"}");
   CHECK(b.WaitFor([&] { return b.Get("/images", Q({{"scsiId", "5"}})).body.find("RE50_other.img") != std::string::npos; }, 3000));

   // Device list
   b.Get("/deviceList");
   CHECK(b.WaitFor([&] { return b.Get("/devicelist.json").body.find("\"id\":5,\"type\":\"Removable\"") != std::string::npos; }, 3000));

   CHECK(b.Get("/nonexistent").status == 404);
   CHECK(b.bus.protocolErrors == 0);
   zc::LinkStats st = b.link->Stats();
   CHECK(st.messagesDropped == 0 && st.messagesOversize == 0 && st.payloadsTruncated == 0);
   printf("  %u writes, %u reads, %u messages in, %u packets out\n", b.bus.writes.load(), b.bus.reads.load(),
          st.messagesReceived, st.packetsSent);
}

static void TestRescan() {
   printf("controller: rescan with and without server support\n");
   {
      Bench b;
      b.Start();
      CHECK(b.WaitFor([&] { return b.StatusIsCurrent() && b.controller->GetState() == zc::State::Normal; }, 10000));
      uint32_t ticket = 0;
      std::string error;
      CHECK(b.controller->RescanRequest(&ticket, &error));
      zc::HttpResponse r;
      CHECK(b.WaitFor([&] { return b.controller->RescanAck(ticket, &r); }, 2000));
      CHECK(r.body == "{\"status\": \"ok\", \"generation\": 0, \"result\": 0}");
      CHECK(b.WaitFor([&] { return b.Get("/status").body.find("\"rescanGeneration\":1") != std::string::npos; }, 4000));
   }
   {
      Bench b;
      b.master.rescanSupported = false;
      b.Start();
      CHECK(b.WaitFor([&] { return b.StatusIsCurrent() && b.controller->GetState() == zc::State::Normal; }, 10000));
      uint32_t ticket = 0;
      std::string error;
      CHECK(b.controller->RescanRequest(&ticket, &error));
      zc::HttpResponse r;
      CHECK(!b.WaitFor([&] { return b.controller->RescanAck(ticket, &r); }, 2000));
      bool unhandled = false;
      {
         std::lock_guard<std::mutex> guard(b.master.mutex);
         for (auto& l : b.master.log) unhandled |= l.find("unhandled client command") != std::string::npos;
      }
      CHECK(unhandled);
   }
}

static void TestServerReboot() {
   printf("controller: server reboot (MSC cycle) and a lost subscription\n");
   Bench b;
   b.Start();
   CHECK(b.WaitFor([&] { return b.StatusIsCurrent() && b.controller->GetState() == zc::State::Normal; }, 10000));
   int connects = b.platform.connects;

   // The server reboots: its handshake starts over; the controller keeps WiFi
   b.master.devices[1].ejected = true;
   uint32_t t0 = sim::Now();
   b.master.Boot();
   CHECK(b.WaitFor([&] { return b.master.Running() && b.StatusIsCurrent(); }, 15000));
   printf("  /status current again %u ms after the server's reboot\n", sim::Now() - t0);
   CHECK(b.platform.connects == connects + 1);  // Asked again; the platform keeps the association

   // The server forgets the subscription: the controller subscribes again
   sim::Sleep(2000);  // Let the subscribes of the handshake drain
   b.master.DropSubscription();
   b.master.devices[1].ejected = false;
   t0 = sim::Now();
   CHECK(b.WaitFor([&] { return b.master.Subscribed(); }, 15000));
   CHECK(b.WaitFor([&] { return b.StatusIsCurrent(); }, 3000));
   printf("  resubscribed %u ms after the subscription was lost\n", sim::Now() - t0);
   CHECK(b.platform.Logged("No status from the server, subscribing again."));
   CHECK(b.bus.protocolErrors == 0);
}

static void TestColdBoot() {
   printf("controller: started together with the server\n");
   {
      Bench b;
      uint32_t t0 = sim::Now();
      b.Start(false);  // Not up yet at the server's boot-time probe
      sim::Sleep(300);
      b.bus.slavePresent = true;
      CHECK(b.WaitFor([&] { return b.StatusIsCurrent() && b.master.Running(); }, 15000));
      printf("  with the re-detect: /status populated %u ms after the server's boot\n", sim::Now() - t0);
   }
   {
      Bench b;
      b.master.redetectSupported = false;
      b.Start(false);
      sim::Sleep(300);
      b.bus.slavePresent = true;
      CHECK(!b.WaitFor([&] { return b.master.Running(); }, 5000));
      printf("  without it: no handshake after 5 s, as expected\n");
   }
}

static void TestInitialWifiRetry() {
   printf("controller: initial WiFi failure and retry\n");
   Bench b;
   b.platform.failConnect = true;
   b.Start();
   CHECK(b.WaitFor([&] { return b.platform.Logged("Failed to connect to WiFi, retrying"); }, 5000));
   CHECK(b.platform.connects == 1 && !b.platform.httpStarted);
   b.platform.failConnect = false;
   CHECK(b.WaitFor([&] { return b.master.Running() && b.StatusIsCurrent(); }, 10000));
   CHECK(b.platform.connects == 2 && b.platform.httpStarted);
}

static void TestWifiLoss() {
   printf("controller: WiFi lost and back\n");
   Bench b;
   b.Start();
   CHECK(b.WaitFor([&] { return b.StatusIsCurrent() && b.controller->GetState() == zc::State::Normal; }, 10000));
   b.platform.failConnect = true;
   b.platform.linkUp = false;
   CHECK(b.WaitFor([&] { return b.platform.Logged("Failed to reconnect to WiFi, retrying: no answer; network seen at -50 dBm"); }, 5000));
   b.platform.failConnect = false;
   CHECK(b.WaitFor([&] { return b.controller->GetState() == zc::State::Normal && b.platform.linkUp; }, 10000));
   CHECK(b.master.Running());
}

static void TestI2cUpgrade(const std::vector<uint8_t>& image, const std::vector<uint8_t>& uf2, const char* what) {
   printf("controller: firmware push over I2C, %s (%zu bytes)\n", what, uf2.size());
   Bench b;
   uint32_t t0 = sim::Now();
   b.Start(true, &uf2);  // Boot() pushes the file before the handshake
   printf("  push took %u ms\n", sim::Now() - t0);
   CHECK(b.master.FirmwareFileRemoved());
   CHECK(b.platform.sink.finished && b.platform.sink.data == image);
   CHECK(b.WaitFor([&] { return b.platform.restartRequested.load(); }, 3000));
   CHECK(b.bus.protocolErrors == 0);
}

static void TestI2cUpgradeRefused() {
   printf("controller: a Pico UF2 on the card is refused\n");
   Bench b;
   auto image = FakeImage(30000, 9);
   auto rp2040 = MakeUf2(image, 0x10000000, 0xE48BFF56);
   b.Start(true, &rp2040);
   CHECK(!b.master.FirmwareFileRemoved());
   CHECK(b.platform.sink.data.empty() && !b.platform.restartRequested);
   bool aborted = false;
   {
      std::lock_guard<std::mutex> guard(b.master.mutex);
      for (auto& l : b.master.log) aborted |= l.find("failed after 3 attempts at offset: 0") != std::string::npos;
   }
   CHECK(aborted);
   CHECK(b.platform.Logged("Refusing the firmware upgrade: UF2 for another chip family"));
   // The handshake runs normally afterwards
   CHECK(b.WaitFor([&] { return b.StatusIsCurrent() && b.controller->GetState() == zc::State::Normal; }, 10000));
}

int main(int argc, char** argv) {
   const char* uf2Path = nullptr;
   const char* binPath = nullptr;
   for (int i = 1; i + 1 < argc; i++) {
      if (strcmp(argv[i], "--uf2") == 0) uf2Path = argv[++i];
      else if (strcmp(argv[i], "--bin") == 0) binPath = argv[++i];
   }

   TestLink();
   TestFirmwareStream();
   TestHandshake(false);
   TestHandshake(true);
   TestRescan();
   TestServerReboot();
   TestColdBoot();
   TestInitialWifiRetry();
   TestWifiLoss();
   {
      auto image = FakeImage(200000, 11);
      TestI2cUpgrade(image, MakeUf2(image, 0x20000, zc::kUf2Family), "test image UF2");
   }
   TestI2cUpgradeRefused();

   if (uf2Path && binPath) {
      auto uf2 = ReadFile(uf2Path);
      auto bin = ReadFile(binPath);
      printf("firmware stream: the build's UF2 against its .bin\n");
      CHECK(!uf2.empty() && !bin.empty());
      BufferSink sink;
      zc::FirmwareStream s;
      s.Start(&sink);
      CHECK(FeedAll(s, uf2, 12) && s.Finish());
      CHECK(sink.data == bin);
      CHECK(zc::FirmwareStream::Probe(bin.data(), bin.size()) == nullptr);
      TestI2cUpgrade(bin, uf2, "the build's UF2");
   }

   printf("%d checks, %d failed\n", g_checks, g_failures);
   return g_failures ? 1 : 0;
}
