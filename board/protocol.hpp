#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>

namespace open_dog_hardware
{
using Payload = std::array<uint8_t, 8>;

struct MotorRanges
{
  double position, velocity, torque;
};

struct Feedback
{
  double position, velocity, torque;
  unsigned state, mos_temperature, rotor_temperature;
};

inline uint32_t little_u32(const uint8_t *bytes)
{
  return uint32_t(bytes[0]) | (uint32_t(bytes[1]) << 8) |
         (uint32_t(bytes[2]) << 16) | (uint32_t(bytes[3]) << 24);
}

inline bool valid_watchdog(uint32_t ticks)
{
  return ticks >= 1000 && ticks <= 6000;  // 50–300 ms
}

inline float little_float(const uint8_t *bytes)
{
  const auto bits = little_u32(bytes);
  float value;
  static_assert(sizeof(value) == sizeof(bits));
  std::memcpy(&value, &bits, sizeof(value));
  return value;
}

inline Feedback decode_feedback(const Payload &data, const MotorRanges &range)
{
  const auto scale = [](unsigned value, double limit, unsigned max) {
    return (2.0 * value / max - 1.0) * limit;
  };
  return {scale((unsigned(data[1]) << 8) | data[2], range.position, 65535),
          scale((unsigned(data[3]) << 4) | (data[4] >> 4), range.velocity, 4095),
          scale((unsigned(data[4] & 15) << 8) | data[5], range.torque, 4095),
          unsigned(data[0] >> 4), data[6], data[7]};
}

inline Payload effort_payload(double effort, double range)
{
  const auto encoded = unsigned(std::lround((std::clamp(effort / range, -1.0, 1.0) + 1.0) * 2047.5));
  // MIT command with Kp = Kd = 0. The controller has already applied PD.
  return {0x80, 0, 0x80, 0, 0, 0, uint8_t(encoded >> 8), uint8_t(encoded)};
}

inline Payload command_payload(uint8_t command)
{
  return {0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, command};
}

inline Payload query_payload(unsigned id, uint8_t op, uint8_t reg = 0)
{
  return {uint8_t(id), uint8_t(id >> 8), op, reg, 0, 0, 0, 0};
}

inline uint16_t imu_crc(const uint8_t *bytes)
{
  uint16_t crc = 0xffff;
  for (unsigned i = 0; i < 16; ++i) {
    crc ^= uint16_t(bytes[i]) << 8;
    for (int bit = 0; bit < 8; ++bit) {
      crc = uint16_t((crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0));
    }
  }
  return crc;
}

// Original dm_imu outputs acceleration, gyro and Euler angles in three
// consecutive 19-byte packets. Publish only a complete CRC-valid sample.
class ImuDecoder
{
public:
  bool feed(uint8_t byte, std::array<double, 9> &sample)
  {
    buffer_[size_++] = byte;
    if (size_ != buffer_.size()) {
      return false;
    }
    const auto terminator = buffer_[18];
    bool valid = buffer_[3] == 1 && (terminator == 0x0d || terminator == 0x0a);
    for (unsigned part = 0; part < 3; ++part) {
      const auto *packet = buffer_.data() + 19 * part;
      valid = valid && packet[0] == 0x55 && packet[1] == 0xaa && packet[2] == 1 &&
        packet[18] == terminator && imu_crc(packet) == (unsigned(packet[16]) | (unsigned(packet[17]) << 8));
      for (unsigned axis = 0; axis < 3; ++axis) {
        sample[3 * part + axis] = little_float(packet + 4 + 4 * axis);
        valid = valid && std::isfinite(sample[3 * part + axis]);
      }
    }
    valid = valid && buffer_[22] != 1 && buffer_[41] != 1 && buffer_[22] != buffer_[41];
    if (valid) {
      size_ = 0;
      return true;
    }
    std::memmove(buffer_.data(), buffer_.data() + 1, buffer_.size() - 1);
    --size_;
    return false;
  }

private:
  std::array<uint8_t, 57> buffer_{};
  unsigned size_{0};
};
}
