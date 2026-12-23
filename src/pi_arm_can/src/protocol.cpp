#include "pi_arm_can/protocol.hpp"

#include <cmath>
#include <limits>
#include <string>

namespace pi_arm_can
{
namespace
{

void validate_motor_id(const std::uint8_t motor_id)
{
  if (motor_id == 0U || kCanIdBase + motor_id > 0x7FFU) {
    throw std::invalid_argument("motor_id must produce a valid standard CAN identifier");
  }
}

}  // namespace

CanFrame make_request(const std::uint8_t motor_id, const Opcode opcode)
{
  validate_motor_id(motor_id);
  CanFrame frame;
  frame.id = kCanIdBase + motor_id;
  frame.data[0] = static_cast<std::uint8_t>(opcode);
  return frame;
}

CanFrame make_torque_command(const std::uint8_t motor_id, const int iq_raw)
{
  if (iq_raw < -2048 || iq_raw > 2048) {
    throw std::out_of_range("CAN torque current outside [-2048, 2048]");
  }
  auto frame = make_request(motor_id, Opcode::TORQUE_CONTROL);
  write_le<std::int16_t>(&frame.data[4], static_cast<std::int16_t>(iq_raw));
  return frame;
}

CanFrame make_position_command(
  const std::uint8_t motor_id, const double protocol_angle_deg,
  const double max_protocol_speed_dps)
{
  if (!std::isfinite(protocol_angle_deg) || !std::isfinite(max_protocol_speed_dps)) {
    throw std::invalid_argument("protocol position command values must be finite");
  }

  const auto speed = std::floor(std::abs(max_protocol_speed_dps));
  if (speed < 1 || speed > std::numeric_limits<std::uint16_t>::max()) {
    throw std::out_of_range("protocol speed must be representable in [1, 65535] dps without increasing its limit");
  }

  if (protocol_angle_deg * 100.0 < std::numeric_limits<std::int32_t>::min() - 0.5 ||
    protocol_angle_deg * 100.0 > std::numeric_limits<std::int32_t>::max() + 0.5)
  {throw std::out_of_range("protocol angle exceeds the 0.01 degree int32 range");}
  const auto angle = std::llround(protocol_angle_deg * 100.0);
  if (angle < std::numeric_limits<std::int32_t>::min() ||
    angle > std::numeric_limits<std::int32_t>::max())
  {
    throw std::out_of_range("protocol angle exceeds the 0.01 degree int32 range");
  }

  auto frame = make_request(motor_id, Opcode::POSITION_CONTROL_2);
  frame.data[1] = 0U;
  write_le<std::uint16_t>(&frame.data[2], static_cast<std::uint16_t>(speed));
  write_le<std::int32_t>(&frame.data[4], static_cast<std::int32_t>(angle));
  return frame;
}

std::int64_t decode_signed_56_le(const std::uint8_t * const data, const std::size_t size)
{
  if (data == nullptr || size != 7U) {
    throw std::invalid_argument("signed 56-bit value requires exactly seven bytes");
  }
  std::uint64_t value = 0U;
  for (std::size_t i = 0; i < size; ++i) {
    value |= static_cast<std::uint64_t>(data[i]) << (8U * i);
  }
  if ((value & (std::uint64_t{1} << 55U)) != 0U) {
    value |= 0xFF00000000000000ULL;
  }
  return static_cast<std::int64_t>(value);
}

double decode_multi_turn_angle_deg(const CanFrame & frame)
{
  if (frame.data[0] != static_cast<std::uint8_t>(Opcode::READ_MULTI_TURN_ANGLE)) {
    throw std::invalid_argument("frame is not a multi-turn angle response");
  }
  return static_cast<double>(decode_signed_56_le(&frame.data[1], 7U)) / 100.0;
}

}  // namespace pi_arm_can
