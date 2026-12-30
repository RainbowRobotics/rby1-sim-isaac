// SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
// SPDX-License-Identifier: Apache-2.0
//
// Batch driver that runs the rby1-sdk C++ real-time protocol codec for the
// cross-check in tests/codec/test_cpp_crosscheck.py. One process serves a
// whole batch, because starting a process per packet would make 10k cases slow.
//
// stdin : repeated  op:u8 | body_size:u32 | body
// stdout: repeated  body_size:u32 | body      (one response per request)
//
//   op 1 build state    body: N:u8 t:f64 ready[N]:u8 P[N] V[N] C[N] T[N]:f64   -> packet
//   op 2 build command  body: N:u8 mode[N]:u8 target[N]:f64 fbg[N]:u32 fft[N]:f64 finished:u8 -> packet
//   op 3 parse state    body: packet -> valid:u8 consumed:i32 [N:u8 t ready[N]:u8 P V C T]
//   op 4 parse command  body: packet -> valid:u8 consumed:i32 [N:u8 mode[N]:u8 target fbg fft finished:u8]
//
// Integers are little-endian, as on every target the protocol runs on.

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <vector>

#include "rby1-sdk/net/real_time_control_protocol.h"

namespace {

constexpr size_t kMaxDof = 255;
constexpr size_t kMaxPacketSize = 33 * kMaxDof + 16;

enum class Op : uint8_t { kBuildState = 1, kBuildCommand = 2, kParseState = 3, kParseCommand = 4 };

class Reader {
 public:
  explicit Reader(const std::vector<uint8_t>& data) : data_(data) {}

  template <typename T>
  T Get() {
    T value;
    Copy(&value, sizeof(T));
    return value;
  }

  template <typename T>
  std::vector<T> GetArray(size_t count) {
    std::vector<T> values(count);
    Copy(values.data(), sizeof(T) * count);
    return values;
  }

  // The SDK takes bool*; std::vector<bool> has no contiguous storage.
  std::unique_ptr<bool[]> GetFlags(size_t count) {
    auto flags = std::make_unique<bool[]>(count);
    for (size_t i = 0; i < count; ++i) {
      flags[i] = Get<uint8_t>() != 0;
    }
    return flags;
  }

 private:
  void Copy(void* out, size_t size) {
    if (offset_ + size > data_.size()) {
      throw std::runtime_error("request body too short");
    }
    std::memcpy(out, data_.data() + offset_, size);
    offset_ += size;
  }

  const std::vector<uint8_t>& data_;
  size_t offset_ = 0;
};

class Writer {
 public:
  template <typename T>
  void Put(const T& value) {
    Append(&value, sizeof(T));
  }

  template <typename T>
  void PutArray(const T* values, size_t count) {
    Append(values, sizeof(T) * count);
  }

  void PutFlags(const bool* flags, size_t count) {
    for (size_t i = 0; i < count; ++i) {
      Put<uint8_t>(flags[i] ? 1 : 0);
    }
  }

  const std::vector<uint8_t>& bytes() const { return bytes_; }

 private:
  void Append(const void* data, size_t size) {
    const auto* begin = static_cast<const uint8_t*>(data);
    bytes_.insert(bytes_.end(), begin, begin + size);
  }

  std::vector<uint8_t> bytes_;
};

std::vector<uint8_t> BuildState(Reader& in) {
  const size_t n = in.Get<uint8_t>();
  const double t = in.Get<double>();
  const auto ready = in.GetFlags(n);
  const auto position = in.GetArray<double>(n);
  const auto velocity = in.GetArray<double>(n);
  const auto current = in.GetArray<double>(n);
  const auto torque = in.GetArray<double>(n);
  std::vector<uint8_t> packet(kMaxPacketSize);
  const int size = rb::BuildRobotStateRTPacket(packet.data(), n, t, ready.get(), position.data(), velocity.data(),
                                               current.data(), torque.data());
  packet.resize(size);
  return packet;
}

std::vector<uint8_t> BuildCommand(Reader& in) {
  const size_t n = in.Get<uint8_t>();
  const auto mode = in.GetFlags(n);
  const auto target = in.GetArray<double>(n);
  const auto feedback_gain = in.GetArray<unsigned int>(n);
  const auto feedforward_torque = in.GetArray<double>(n);
  const bool finished = in.Get<uint8_t>() != 0;
  std::vector<uint8_t> packet(kMaxPacketSize);
  const int size = rb::BuildRobotCommandRTPacket(packet.data(), n, mode.get(), target.data(), feedback_gain.data(),
                                                 feedforward_torque.data(), finished);
  packet.resize(size);
  return packet;
}

// The SDK parser trusts N and does not check it against len, so a mutated packet that still
// validates could read past the datagram. Parsing a zero-padded copy keeps that defined.
std::vector<uint8_t> PaddedForParse(const std::vector<uint8_t>& received) {
  std::vector<uint8_t> packet(received);
  if (packet.size() < kMaxPacketSize) {
    packet.resize(kMaxPacketSize, 0);
  }
  return packet;
}

std::vector<uint8_t> ParseState(const std::vector<uint8_t>& received) {
  Writer out;
  const auto [valid, consumed] = rb::ValidateRTProtocol(received.data(), static_cast<int>(received.size()));
  out.Put<uint8_t>(valid ? 1 : 0);
  out.Put<int32_t>(consumed);
  if (!valid) {
    return out.bytes();
  }
  size_t n = 0;
  double t = 0;
  bool ready[kMaxDof];
  double position[kMaxDof], velocity[kMaxDof], current[kMaxDof], torque[kMaxDof];
  const auto packet = PaddedForParse(received);
  rb::ParseRobotStateRTProtocol(packet.data(), &n, &t, ready, position, velocity, current, torque);
  out.Put<uint8_t>(static_cast<uint8_t>(n));
  out.Put(t);
  out.PutFlags(ready, n);
  out.PutArray(position, n);
  out.PutArray(velocity, n);
  out.PutArray(current, n);
  out.PutArray(torque, n);
  return out.bytes();
}

std::vector<uint8_t> ParseCommand(const std::vector<uint8_t>& received) {
  Writer out;
  const auto [valid, consumed] = rb::ValidateRTProtocol(received.data(), static_cast<int>(received.size()));
  out.Put<uint8_t>(valid ? 1 : 0);
  out.Put<int32_t>(consumed);
  if (!valid) {
    return out.bytes();
  }
  size_t n = 0;
  bool mode[kMaxDof];
  double target[kMaxDof], feedforward_torque[kMaxDof];
  unsigned int feedback_gain[kMaxDof];
  bool finished = false;
  const auto packet = PaddedForParse(received);
  rb::ParseRobotCommandRTProtocol(packet.data(), &n, mode, target, feedback_gain, feedforward_torque, &finished);
  out.Put<uint8_t>(static_cast<uint8_t>(n));
  out.PutFlags(mode, n);
  out.PutArray(target, n);
  out.PutArray(feedback_gain, n);
  out.PutArray(feedforward_torque, n);
  out.Put<uint8_t>(finished ? 1 : 0);
  return out.bytes();
}

bool ReadExact(void* out, size_t size) { return std::fread(out, 1, size, stdin) == size; }

void WriteResponse(const std::vector<uint8_t>& body) {
  const auto size = static_cast<uint32_t>(body.size());
  std::fwrite(&size, sizeof(size), 1, stdout);
  std::fwrite(body.data(), 1, body.size(), stdout);
}

}  // namespace

int main() {
  uint8_t op = 0;
  while (ReadExact(&op, sizeof(op))) {
    uint32_t body_size = 0;
    if (!ReadExact(&body_size, sizeof(body_size))) {
      std::fprintf(stderr, "truncated request header\n");
      return 2;
    }
    std::vector<uint8_t> body(body_size);
    if (!ReadExact(body.data(), body_size)) {
      std::fprintf(stderr, "truncated request body\n");
      return 2;
    }
    try {
      Reader in(body);
      switch (static_cast<Op>(op)) {
        case Op::kBuildState:
          WriteResponse(BuildState(in));
          break;
        case Op::kBuildCommand:
          WriteResponse(BuildCommand(in));
          break;
        case Op::kParseState:
          WriteResponse(ParseState(body));
          break;
        case Op::kParseCommand:
          WriteResponse(ParseCommand(body));
          break;
        default:
          std::fprintf(stderr, "unknown op %u\n", op);
          return 2;
      }
    } catch (const std::exception& error) {
      std::fprintf(stderr, "%s\n", error.what());
      return 2;
    }
  }
  return std::fflush(stdout) == 0 ? 0 : 1;
}
