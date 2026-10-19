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

#include "zc_fwimage.h"

#include <cstring>

namespace zc {

static uint32_t Le32(const uint8_t* p) {
   return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

const char* FirmwareStream::Probe(const uint8_t* data, size_t length) {
   if (length >= 4 && Le32(data) == ZC_UF2_MAGIC_START0) {
      if (length < 32) return "UF2 block too short";
      if (Le32(data + 4) != ZC_UF2_MAGIC_START1) return "bad UF2 block magic";
      uint32_t flags = Le32(data + 8);
      if (!(flags & ZC_UF2_FLAG_FAMILY_ID)) return "UF2 without a family ID";
      if (Le32(data + 28) != ZC_UF2_FAMILY_ESP32S3) return "UF2 for another chip family";
      return nullptr;
   }
   if (length >= 1 && data[0] == ZC_ESP_IMAGE_MAGIC) {
      if (length < 16) return "image header too short";
      uint16_t chip = (uint16_t)(data[12] | (data[13] << 8));
      if (chip != ZC_ESP_CHIP_ID_ESP32S3) return "image for another ESP chip";
      return nullptr;
   }
   return "neither an ESP32-S3 application image nor its UF2";
}

void FirmwareStream::Start(FirmwareSink* sink) {
   Abort();
   error_ = nullptr;
   format_ = Format::Unknown;
   headLength_ = 0;
   blockFill_ = 0;
   written_ = 0;
   nextBlock_ = 0;
   numBlocks_ = 0;
   baseAddress_ = 0;
   uf2Done_ = false;
   sink_ = sink;
   if (sink_ && !sink_->Begin()) {
      sink_ = nullptr;
      Fail("cannot open the update partition");
   }
}

bool FirmwareStream::Fail(const char* why) {
   if (!error_) error_ = why;
   if (sink_) {
      sink_->Abort();
      sink_ = nullptr;
   }
   return false;
}

void FirmwareStream::Abort() {
   if (sink_) {
      sink_->Abort();
      sink_ = nullptr;
   }
}

bool FirmwareStream::Block(const uint8_t* block) {
   if (Le32(block) != ZC_UF2_MAGIC_START0 || Le32(block + 4) != ZC_UF2_MAGIC_START1 ||
       Le32(block + 508) != ZC_UF2_MAGIC_END) {
      return Fail("bad UF2 block magic");
   }
   uint32_t flags = Le32(block + 8);
   uint32_t address = Le32(block + 12);
   uint32_t payloadSize = Le32(block + 16);
   uint32_t blockNo = Le32(block + 20);
   uint32_t numBlocks = Le32(block + 24);
   if (flags & ZC_UF2_FLAG_NOT_MAIN_FLASH) return true;
   if (!(flags & ZC_UF2_FLAG_FAMILY_ID) || Le32(block + 28) != ZC_UF2_FAMILY_ESP32S3) {
      return Fail("UF2 for another chip family");
   }
   if (payloadSize == 0 || payloadSize > 476) return Fail("bad UF2 payload size");
   if (uf2Done_) return Fail("data after the last UF2 block");
   if (nextBlock_ == 0) {
      if (numBlocks == 0) return Fail("bad UF2 block count");
      numBlocks_ = numBlocks;
      baseAddress_ = address;
   }
   if (blockNo != nextBlock_ || numBlocks != numBlocks_) return Fail("UF2 blocks out of order");
   if (address != baseAddress_ + written_) return Fail("UF2 blocks not contiguous");
   if (!sink_->Write(block + 32, payloadSize)) return Fail("flash write failed");
   written_ += payloadSize;
   nextBlock_++;
   if (nextBlock_ == numBlocks_) uf2Done_ = true;
   return true;
}

bool FirmwareStream::Feed(const uint8_t* data, size_t length) {
   if (error_) return false;
   if (!sink_) return Fail("no update in progress");

   if (format_ == Format::Unknown) {
      size_t take = sizeof(head_) - headLength_;
      if (take > length) take = length;
      memcpy(head_ + headLength_, data, take);
      headLength_ += take;
      data += take;
      length -= take;
      if (headLength_ < sizeof(head_)) return true;

      const char* why = Probe(head_, headLength_);
      if (why) return Fail(why);
      format_ = (head_[0] == ZC_ESP_IMAGE_MAGIC) ? Format::Raw : Format::Uf2;
      // Replay the header bytes through the format's own path
      uint8_t head[sizeof(head_)];
      memcpy(head, head_, sizeof(head));
      if (!Feed(head, sizeof(head))) return false;
   }

   if (format_ == Format::Raw) {
      if (length == 0) return true;
      if (!sink_->Write(data, length)) return Fail("flash write failed");
      written_ += length;
      return true;
   }

   while (length > 0) {
      size_t take = sizeof(block_) - blockFill_;
      if (take > length) take = length;
      memcpy(block_ + blockFill_, data, take);
      blockFill_ += take;
      data += take;
      length -= take;
      if (blockFill_ == sizeof(block_)) {
         blockFill_ = 0;
         if (!Block(block_)) return false;
      }
   }
   return true;
}

bool FirmwareStream::Finish() {
   if (error_) return false;
   if (!sink_) return Fail("no update in progress");
   if (format_ == Format::Unknown) return Fail("update too short");
   if (format_ == Format::Uf2 && (!uf2Done_ || blockFill_ != 0)) return Fail("UF2 incomplete");
   FirmwareSink* sink = sink_;
   sink_ = nullptr;
   if (!sink->Finish()) {
      error_ = "image verification failed";
      return false;
   }
   return true;
}

}  // namespace zc
