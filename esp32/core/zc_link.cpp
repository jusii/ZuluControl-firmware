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

#include "zc_link.h"

#include <cstring>

namespace zc {

void SlaveLink::Init(NotifyFn onMessage, void* ctx) {
   LockGuard guard(lock_);
   onMessage_ = onMessage;
   ctx_ = ctx;
   current_ = nullptr;
   InPacket* in;
   while (inFree_.pop(&in)) {}
   while (inReady_.pop(&in)) {}
   for (auto& packet : inPool_) {
      Rewind(&packet);
      inFree_.push(&packet);
   }
   Rewind(&discard_);
   OutPacket* out;
   while (outFree_.pop(&out)) {}
   while (outQueue_.pop(&out)) {}
   for (auto& packet : outPool_) {
      outFree_.push(&packet);
   }
   stats_ = {};
}

ZC_ISR void SlaveLink::Rewind(InPacket* packet) {
   packet->command = 0;
   packet->length = 0;
   packet->pos = 0;
   packet->lengthBytes = 0;
   packet->state = ReceiveState::None;
   packet->oversize = false;
}

// A message is complete: hand it to the task side, or forget it if it was
// parsed only to stay in step with the stream.
ZC_ISR void SlaveLink::Complete() {
   InPacket* packet = current_;
   current_ = nullptr;
   if (packet == &discard_ || packet->oversize) {
      if (packet->oversize) stats_.messagesOversize++;
      if (packet == &discard_) {
         Rewind(packet);
      } else {
         Rewind(packet);
         LockGuard guard(lock_);
         inFree_.push(packet);
      }
      return;
   }

   packet->buffer[packet->length] = 0;
   {
      LockGuard guard(lock_);
      inReady_.push(packet);  // Cannot fail: the pool is no larger than the ring
   }
   stats_.messagesReceived++;
   if (onMessage_) onMessage_(ctx_);
}

ZC_ISR void SlaveLink::OnReceive(const uint8_t* data, size_t length) {
   size_t i = 0;
   while (i < length) {
      if (current_ == nullptr) {
         {
            LockGuard guard(lock_);
            if (!inFree_.pop(&current_)) current_ = nullptr;
         }
         if (current_ == nullptr) {
            stats_.messagesDropped++;
            current_ = &discard_;
         }
         Rewind(current_);
      }

      InPacket* p = current_;
      switch (p->state) {
         case ReceiveState::None:
            p->command = data[i++];
            p->state = ReceiveState::SentCommand;
            break;

         case ReceiveState::SentCommand:
            if (p->lengthBytes == 0) {
               p->length = (uint16_t)(data[i++] << 8);
               p->lengthBytes = 1;
            } else {
               p->length |= data[i++];
               p->lengthBytes = 2;
               p->state = ReceiveState::SentLength;
               p->pos = 0;
               p->oversize = p->length > MAX_MSG_SIZE;
               if (p->length == 0) Complete();
            }
            break;

         case ReceiveState::SentLength: {
            size_t chunk = length - i;
            if (chunk > (size_t)(p->length - p->pos)) chunk = p->length - p->pos;
            if (!p->oversize && p != &discard_) {
               memcpy(p->buffer + p->pos, data + i, chunk);
            }
            p->pos += chunk;
            i += chunk;
            if (p->pos == p->length) Complete();
            break;
         }
      }
   }
}

ZC_ISR size_t SlaveLink::OnRequest(uint8_t* out) {
   if (current_ != nullptr) {
      // A write was left incomplete (the master gave up partway through).
      // Discard it so stale state is not mistaken for the next message.
      InPacket* packet = current_;
      current_ = nullptr;
      stats_.messagesAbandoned++;
      Rewind(packet);
      if (packet != &discard_) {
         LockGuard guard(lock_);
         inFree_.push(packet);
      }
   }

   LockGuard guard(lock_);
   OutPacket* p;
   if (!outQueue_.peek(&p)) {
      out[0] = I2C_CLIENT_NOOP;
      out[1] = 0;
      out[2] = 0;
      stats_.noopsSent++;
      return 3;
   }

   if (!p->headerSent) {
      out[0] = p->command;
      out[1] = (uint8_t)(p->length >> 8);
      out[2] = (uint8_t)p->length;
      if (p->length == 0) {
         outQueue_.pop(&p);
         outFree_.push(p);
         stats_.packetsSent++;
      } else {
         p->headerSent = true;
      }
      return 3;
   }

   size_t chunk = p->length - p->pos;
   if (chunk > BUFFER_LENGTH) chunk = BUFFER_LENGTH;
   memcpy(out, p->buffer + p->pos, chunk);
   p->pos += chunk;
   if (p->pos == p->length) {
      outQueue_.pop(&p);
      outFree_.push(p);
      stats_.packetsSent++;
   }
   return chunk;
}

void SlaveLink::ResetQueueLocked() {
   size_t n = outQueue_.size();
   for (size_t i = 0; i < n; i++) {
      OutPacket* p = nullptr;
      if (!outQueue_.pop(&p)) break;
      if (i == 0 && p->headerSent) {
         outQueue_.push(p);  // In flight: let the master finish reading it
      } else {
         outFree_.push(p);
      }
   }
}

void SlaveLink::ResetQueue() {
   LockGuard guard(lock_);
   ResetQueueLocked();
}

bool SlaveLink::Enqueue(uint8_t command, const uint8_t* payload, uint16_t length) {
   if (command == I2C_CLIENT_RESET_QUEUE) {
      ResetQueue();
      return true;
   }
   if (payload == nullptr) length = 0;
   if (length > MAX_CLIENT_MSG_SIZE) {
      length = MAX_CLIENT_MSG_SIZE;
      stats_.payloadsTruncated++;
   }

   OutPacket* p;
   {
      LockGuard guard(lock_);
      if (!outFree_.pop(&p)) {
         ResetQueueLocked();
         if (!outFree_.pop(&p)) return false;
      }
   }
   p->command = command;
   p->length = length;
   p->pos = 0;
   p->headerSent = false;
   if (length) memcpy(p->buffer, payload, length);

   LockGuard guard(lock_);
   outQueue_.push(p);
   return true;
}

bool SlaveLink::Enqueue(uint8_t command, const char* text) {
   size_t length = text ? strlen(text) : 0;
   if (length > 0xFFFF) length = 0xFFFF;
   return Enqueue(command, (const uint8_t*)text, (uint16_t)length);
}

bool SlaveLink::OutputEmpty() {
   LockGuard guard(lock_);
   return outQueue_.empty();
}

InPacket* SlaveLink::Receive() {
   LockGuard guard(lock_);
   InPacket* p;
   if (!inReady_.pop(&p)) return nullptr;
   return p;
}

void SlaveLink::Release(InPacket* packet) {
   Rewind(packet);
   LockGuard guard(lock_);
   inFree_.push(packet);
}

LinkStats SlaveLink::Stats() {
   LockGuard guard(lock_);
   return stats_;
}

}  // namespace zc
