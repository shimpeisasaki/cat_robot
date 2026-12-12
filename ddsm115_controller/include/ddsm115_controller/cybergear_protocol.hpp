#ifndef DDSM115_CONTROLLER__CYBERGEAR_PROTOCOL_HPP_
#define DDSM115_CONTROLLER__CYBERGEAR_PROTOCOL_HPP_

#include <linux/can.h>

#include <cstdint>
#include <cstring>
#include <limits>
#include <optional>

namespace cybergear
{
constexpr std::uint8_t feedback_type = 2;
constexpr std::uint8_t enable_type = 3;
constexpr std::uint8_t stop_type = 4;
constexpr std::uint8_t read_type = 17;
constexpr std::uint8_t write_type = 18;
constexpr std::uint8_t fault_type = 21;
constexpr std::uint16_t run_mode = 0x7005;
constexpr std::uint16_t speed_reference = 0x700a;
constexpr std::uint16_t current_limit = 0x7018;
constexpr std::uint32_t speed_mode = 2;
constexpr std::uint8_t reset_status = 0;
constexpr std::uint8_t running_status = 2;
constexpr double max_velocity = 30.0;
constexpr double radians_per_second_per_rpm = 6.2831853071795864769 / 60.0;

inline can_frame command(std::uint8_t type, std::uint8_t host, std::uint8_t motor)
{
  can_frame frame{};
  frame.can_id = CAN_EFF_FLAG | (canid_t{type} << 24) | (canid_t{host} << 8) | motor;
  frame.len = 8;
  return frame;
}

inline can_frame parameter(
  std::uint8_t type, std::uint8_t host, std::uint8_t motor, std::uint16_t index,
  std::uint32_t value = 0)
{
  auto frame = command(type, host, motor);
  frame.data[0] = index & 0xff;
  frame.data[1] = index >> 8;
  for (unsigned byte = 0; byte < 4; ++byte) {
    frame.data[4 + byte] = (value >> (8 * byte)) & 0xff;
  }
  return frame;
}

inline std::uint32_t float_bits(float value)
{
  std::uint32_t bits;
  static_assert(sizeof(bits) == sizeof(value) && std::numeric_limits<float>::is_iec559);
  std::memcpy(&bits, &value, sizeof(bits));
  return bits;
}

inline bool is_reply(
  const can_frame & frame, std::uint8_t type, std::uint8_t host, std::uint8_t motor)
{
  constexpr canid_t mask = CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_ERR_FLAG | 0x1f00ffff;
  return frame.len == 8 && (frame.can_id & mask) ==
         (CAN_EFF_FLAG | (canid_t{type} << 24) | (canid_t{motor} << 8) | host);
}

inline bool reports_fault(const can_frame & frame, std::uint8_t host, std::uint8_t motor)
{
  // Type 21 uses the host in bits 15:8, unlike type 2 and type 17 replies.
  return is_reply(frame, fault_type, motor, host) &&
         (frame.data[0] || frame.data[1] || frame.data[2] || frame.data[3]);
}

struct Feedback
{
  double velocity;
  double torque;
  double temperature;
  std::uint8_t faults;
  std::uint8_t mode;
};

inline std::optional<Feedback> decode_feedback(
  const can_frame & frame, std::uint8_t host, std::uint8_t motor)
{
  if (!is_reply(frame, feedback_type, host, motor)) {return std::nullopt;}
  const auto word = [&frame](int offset) {
      return (std::uint16_t{frame.data[offset]} << 8) | frame.data[offset + 1];
    };
  return Feedback{
    word(2) * (2.0 * max_velocity / 65535.0) - max_velocity,
    word(4) * (24.0 / 65535.0) - 12.0,
    word(6) / 10.0,
    static_cast<std::uint8_t>((frame.can_id >> 16) & 0x3f),
    static_cast<std::uint8_t>((frame.can_id >> 22) & 0x03)};
}

inline std::optional<std::uint32_t> decode_parameter(
  const can_frame & frame, std::uint8_t host, std::uint8_t motor, std::uint16_t index)
{
  if (!is_reply(frame, read_type, host, motor) ||
    frame.data[0] != (index & 0xff) || frame.data[1] != (index >> 8))
  {
    return std::nullopt;
  }
  if (index == run_mode) {
    // run_mode is uint8. Firmware may populate the other three data bytes.
    return frame.data[4];
  }
  std::uint32_t value = 0;
  for (unsigned byte = 0; byte < 4; ++byte) {
    value |= std::uint32_t{frame.data[4 + byte]} << (8 * byte);
  }
  return value;
}
}  // namespace cybergear

#endif  // DDSM115_CONTROLLER__CYBERGEAR_PROTOCOL_HPP_
