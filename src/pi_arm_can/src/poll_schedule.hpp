#pragma once

#include "pi_arm_can/can_driver.hpp"

#include <algorithm>

namespace pi_arm_can::detail
{

// Owned by the I/O thread. The caller holds the state lock while building the batch.
class PollSchedule
{
public:
  using Clock = std::chrono::steady_clock;

  explicit PollSchedule(const DriverConfig & config)
  : config_(config)
  {
    frames_.reserve(3U * config_.motor_ids.size());
  }

  void reset()
  {
    phase_ = 0;
    previous_ = {};
  }

  const std::vector<CanFrame> & next(
    const std::unordered_map<std::uint8_t, MotorState> & states,
    DriverMode mode, Clock::time_point now)
  {
    frames_.clear();
    const auto & ids = config_.motor_ids;
    const auto divider = config_.status1_poll_divider;
    if (config_.state_poll_interval == std::chrono::milliseconds(10)) {
      // Keep absolute samples together. One status-1 slot per motor per divider.
      for (const auto id : ids) {
        frames_.push_back(make_request(id, Opcode::READ_MULTI_TURN_ANGLE));
      }
      for (const auto id : ids) {
        if (mode != DriverMode::CONTROL || config_.read_only ||
          !fresh_control_reply(states.at(id), now))
        {
          frames_.push_back(make_request(id, Opcode::READ_STATUS_2));
        }
      }
      for (std::size_t index = 0; index < ids.size(); ++index) {
        if (phase_ == index * divider / ids.size()) {
          frames_.push_back(make_request(ids[index], Opcode::READ_STATUS_1));
        }
      }
    } else {
      // Preserve polling order and frequency for 50 Hz and maintenance tools.
      for (const auto id : ids) {
        frames_.push_back(make_request(id, Opcode::READ_STATUS_2));
        frames_.push_back(make_request(id, Opcode::READ_MULTI_TURN_ANGLE));
        if (phase_ == 0) {
          frames_.push_back(make_request(id, Opcode::READ_STATUS_1));
        }
      }
    }
    phase_ = (phase_ + 1) % divider;
    previous_ = now;
    return frames_;
  }

private:
  bool fresh_control_reply(const MotorState & state, Clock::time_point now) const
  {
    // Each actual A1/A4 reply covers at most one poll. A queued command or a
    // fallback 9C must never extend that window or satisfy an ACK watchdog.
    const auto ack = std::max(state.position_ack_update, state.torque_ack_update);
    return previous_ != Clock::time_point{} && ack > previous_ && ack <= now &&
           now - ack <= config_.state_poll_interval &&
           state.status1_valid && state.status2_valid && state.error_state == 0 &&
           (state.motor_state == 0x00 || state.motor_state == 0x30);
  }

  const DriverConfig & config_;
  std::vector<CanFrame> frames_;
  std::size_t phase_{0};
  Clock::time_point previous_{};
};

}  // namespace pi_arm_can::detail
