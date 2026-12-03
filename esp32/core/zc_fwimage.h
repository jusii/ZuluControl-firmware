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

// Firmware update stream. Accepts either a raw ESP application image (the
// .bin the build writes) or a UF2 wrapping one (`idf.py uf2-app`), fed in
// pieces of any size. It writes the application bytes in
// order to a FirmwareSink. The sink is the OTA partition on the board and a
// buffer in the unit tests. The image's own SHA-256 is checked by the sink
// when it finishes (esp_ota_end); the stream only checks the container.

#pragma once

#include <cstddef>
#include <cstdint>

#if defined(ESP_PLATFORM)
#include "sdkconfig.h"
#endif

namespace zc {

#if CONFIG_IDF_TARGET_ESP32C3
constexpr char kClientPlatform[] = "esp32c3";
constexpr uint32_t kUf2Family = 0xD42BA06Cu;
constexpr uint16_t kEspChipId = 0x0005;
#else
constexpr char kClientPlatform[] = "esp32s3";
constexpr uint32_t kUf2Family = 0xC47E5767u;
constexpr uint16_t kEspChipId = 0x0009;
#endif

class FirmwareSink {
public:
   virtual ~FirmwareSink() = default;
   virtual bool Begin() = 0;
   // Application bytes, in order, starting at offset 0
   virtual bool Write(const uint8_t* data, size_t length) = 0;
   // Verifies the image and makes it the one to boot
   virtual bool Finish() = 0;
   virtual void Abort() = 0;
};

#define ZC_UF2_MAGIC_START0 0x0A324655u
#define ZC_UF2_MAGIC_START1 0x9E5D5157u
#define ZC_UF2_MAGIC_END    0x0AB16F30u
#define ZC_UF2_FLAG_NOT_MAIN_FLASH 0x00000001u
#define ZC_UF2_FLAG_FAMILY_ID      0x00002000u
#define ZC_ESP_IMAGE_MAGIC 0xE9

class FirmwareStream {
public:
   enum class Format { Unknown, Uf2, Raw };

   // Checks the first bytes of an update before anything is written:
   // returns nullptr if they start an image for this chip, else the reason.
   // Needs 32 bytes for a UF2 and 16 for a raw image.
   static const char* Probe(const uint8_t* data, size_t length);

   void Start(FirmwareSink* sink);
   // Returns false once anything is wrong; the stream then stays failed.
   bool Feed(const uint8_t* data, size_t length);
   // The whole image arrived and the sink accepted it
   bool Finish();
   void Abort();

   bool Active() const { return sink_ != nullptr; }
   bool Failed() const { return error_ != nullptr; }
   const char* Error() const { return error_; }
   uint32_t Written() const { return written_; }
   Format GetFormat() const { return format_; }

private:
   bool Fail(const char* why);
   bool Block(const uint8_t* block);

   FirmwareSink* sink_ = nullptr;
   const char* error_ = nullptr;
   Format format_ = Format::Unknown;
   uint8_t head_[32];
   size_t headLength_ = 0;
   uint8_t block_[512];
   size_t blockFill_ = 0;
   uint32_t written_ = 0;
   uint32_t nextBlock_ = 0;
   uint32_t numBlocks_ = 0;
   uint32_t baseAddress_ = 0;
   bool uf2Done_ = false;
};

}  // namespace zc
