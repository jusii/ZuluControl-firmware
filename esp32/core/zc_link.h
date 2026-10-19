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

// The I2C slave side of the protocol, free of any hardware: the receive
// parser and the reply state machine of the Pico build's i2c_slave_handler
// (src/ZuluControlI2CClient.cpp), with static packet pools so that both run
// from an interrupt handler.
//
// Receive: the master's bytes are a stream of [cmd][len_hi][len_lo][payload]
// messages. A message may span several write transactions (the master splits
// anything longer than its Wire buffer); only a read from the master starts
// a new message, and it discards a message left incomplete.
//
// Reply: each master read gets the 3-byte header of the queued packet, then
// its payload in bursts of at most BUFFER_LENGTH bytes, or a NOOP header when
// nothing is queued. The master reads exactly that many bytes, so the state
// advances by byte count only.

#pragma once

#include <cstddef>
#include <cstdint>

#include "zc_port.h"
#include "zc_protocol.h"

namespace zc {

enum class ReceiveState : uint8_t { None, SentCommand, SentLength };

struct InPacket {
   uint8_t command;
   uint16_t length;
   uint16_t pos;
   uint8_t lengthBytes;   // Number of length bytes seen
   ReceiveState state;
   bool oversize;         // Longer than MAX_MSG_SIZE: consumed, never delivered
   uint8_t buffer[MAX_MSG_SIZE + 1];  // Always NUL terminated after length
};

struct OutPacket {
   uint8_t command;
   uint16_t length;
   uint16_t pos;
   bool headerSent;
   uint8_t buffer[MAX_CLIENT_MSG_SIZE];
};

template <typename T, size_t N>
class Ring {
public:
   ZC_INLINE bool push(T item) {
      if (count_ == N) return false;
      items_[(head_ + count_) % N] = item;
      count_++;
      return true;
   }
   ZC_INLINE bool pop(T* item) {
      if (count_ == 0) return false;
      *item = items_[head_];
      head_ = (head_ + 1) % N;
      count_--;
      return true;
   }
   ZC_INLINE bool peek(T* item) const {
      if (count_ == 0) return false;
      *item = items_[head_];
      return true;
   }
   ZC_INLINE size_t size() const { return count_; }
   ZC_INLINE bool empty() const { return count_ == 0; }
   ZC_INLINE bool full() const { return count_ == N; }

private:
   T items_[N];
   size_t head_ = 0;
   size_t count_ = 0;
};

struct LinkStats {
   uint32_t messagesReceived;
   uint32_t messagesDropped;    // No free input buffer
   uint32_t messagesOversize;   // Length above MAX_MSG_SIZE
   uint32_t messagesAbandoned;  // Incomplete when the master read
   uint32_t packetsSent;
   uint32_t noopsSent;
   uint32_t payloadsTruncated;  // Outgoing payload above MAX_CLIENT_MSG_SIZE
};

class SlaveLink {
public:
   typedef void (*NotifyFn)(void* ctx);

   // Fills the pools. onMessage, if set, is called from the receive path
   // whenever a complete message is ready.
   void Init(NotifyFn onMessage = nullptr, void* ctx = nullptr);

   // Interrupt side (placed in IRAM on the board)
   // Bytes the master wrote.
   void OnReceive(const uint8_t* data, size_t length);
   // The master wants to read: writes the reply into out (at least 8 bytes)
   // and returns its length.
   size_t OnRequest(uint8_t* out);

   // Task side
   // Queues a packet; a payload above MAX_CLIENT_MSG_SIZE is cut there, since
   // the server drops longer ones. A full queue is reset first, as on the Pico.
   bool Enqueue(uint8_t command, const uint8_t* payload = nullptr, uint16_t length = 0);
   bool Enqueue(uint8_t command, const char* text);
   // Drops every queued packet except one whose header is already out, so
   // the master never reads a payload that belongs to no header.
   void ResetQueue();
   bool OutputEmpty();
   // Takes the next complete message; give it back with Release.
   InPacket* Receive();
   void Release(InPacket* packet);

   LinkStats Stats();

private:
   void Complete();
   void Rewind(InPacket* packet);
   void ResetQueueLocked();

   Lock lock_;
   NotifyFn onMessage_ = nullptr;
   void* ctx_ = nullptr;

   InPacket inPool_[INPUT_BUFFER_COUNT];
   InPacket discard_;          // Parses a message for which no buffer was free
   InPacket* current_ = nullptr;
   Ring<InPacket*, INPUT_BUFFER_COUNT> inFree_;
   Ring<InPacket*, INPUT_BUFFER_COUNT> inReady_;

   OutPacket outPool_[OUTPUT_BUFFER_COUNT];
   Ring<OutPacket*, OUTPUT_BUFFER_COUNT> outFree_;
   Ring<OutPacket*, OUTPUT_BUFFER_COUNT> outQueue_;

   LinkStats stats_ = {};
};

}  // namespace zc
