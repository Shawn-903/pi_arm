#include "poll_schedule.hpp"

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <vector>

namespace
{
using namespace std::chrono_literals;
using namespace pi_arm_can;
using detail::PollSchedule;

struct Polling : public testing::Test
{
  DriverConfig config{"vcan0", {6, 2, 4, 1, 5, 3}, false, 10ms, 10};
  const PollSchedule::Clock::time_point start{1s};
  std::unordered_map<std::uint8_t, MotorState> states;

  void SetUp() override
  {
    for (const auto id : config.motor_ids) {
      auto & state = states[id];
      state.motor_id = id;
      state.angle_valid = state.status1_valid = state.status2_valid = true;
      state.angle_update = state.status1_update = state.status2_update = start;
      state.motor_state = 0x30;
    }
  }
};

std::vector<std::uint8_t> ids_for(const std::vector<CanFrame> & batch, Opcode opcode)
{
  std::vector<std::uint8_t> ids;
  for (const auto & frame : batch) {
    if (frame.data[0] == static_cast<std::uint8_t>(opcode)) {
      ids.push_back(frame.id - kCanIdBase);
    }
  }
  return ids;
}

TEST_F(Polling, GroupsSixAnglesAndSpreadsFaultPollsOverEachTenTicks)
{
  PollSchedule schedule(config);
  for (int window = 0; window < 10; ++window) {
    std::vector<std::uint8_t> faults;
    for (int phase = 0; phase < 10; ++phase) {
      const auto now = start + 100ms * window + 10ms * phase;
      const auto & batch = schedule.next(states, DriverMode::MONITORING, now);
      ASSERT_GE(batch.size(), 12U);
      ASSERT_LE(batch.size(), 13U);
      for (std::size_t i = 0; i < 6; ++i) {
        EXPECT_EQ(batch[i].id, kCanIdBase + config.motor_ids[i]);
        EXPECT_EQ(batch[i].data[0], 0x92);
      }
      EXPECT_EQ(ids_for(batch, Opcode::READ_STATUS_2), config.motor_ids);
      const auto ids = ids_for(batch, Opcode::READ_STATUS_1);
      faults.insert(faults.end(), ids.begin(), ids.end());
    }
    EXPECT_EQ(faults, config.motor_ids);
  }
}

TEST_F(Polling, OnlySkipsStatus2OncePerFreshHealthyAxisReply)
{
  PollSchedule schedule(config);
  schedule.next(states, DriverMode::CONTROL, start);
  states[2].torque_ack_update = start + 3ms;
  states[4].position_ack_update = start + 8ms;
  states[1].status2_update = start + 9ms;  // A 9C is not a control reply.
  states[5].position_ack_update = start + 4ms;
  states[5].error_state = 1;
  states[3].position_ack_update = start + 6ms;
  states[3].motor_state = 0x10;
  const auto & batch = schedule.next(states, DriverMode::CONTROL, start + 10ms);
  EXPECT_EQ(ids_for(batch, Opcode::READ_MULTI_TURN_ANGLE), config.motor_ids);
  EXPECT_EQ(ids_for(batch, Opcode::READ_STATUS_2), (std::vector<std::uint8_t>{6, 1, 5, 3}));
  // Even if the next tick is early, an old reply cannot cover two polls.
  EXPECT_EQ(ids_for(schedule.next(states, DriverMode::CONTROL, start + 16ms),
    Opcode::READ_STATUS_2), config.motor_ids);
  states[2].torque_ack_update = start + 18ms;
  EXPECT_EQ(ids_for(schedule.next(states, DriverMode::CONTROL, start + 30ms),
    Opcode::READ_STATUS_2), config.motor_ids);
}

TEST_F(Polling, MonitoringReconnectAndReadOnlyRequireFullFeedback)
{
  PollSchedule schedule(config);
  schedule.next(states, DriverMode::CONTROL, start);
  auto check = [&](DriverMode mode, int tick) {
      const auto now = start + tick * 10ms;
      for (auto & pair : states) {pair.second.position_ack_update = now - 1ms;}
      return ids_for(schedule.next(states, mode, now), Opcode::READ_STATUS_2);
    };
  EXPECT_TRUE(check(DriverMode::CONTROL, 1).empty());
  EXPECT_EQ(check(DriverMode::MONITORING, 2), config.motor_ids);
  schedule.reset();
  EXPECT_EQ(check(DriverMode::CONTROL, 3), config.motor_ids);
  config.read_only = true;
  EXPECT_EQ(check(DriverMode::CONTROL, 4), config.motor_ids);
}

TEST_F(Polling, KeepsOriginalOrderAndDividerAtFiftyHz)
{
  config.state_poll_interval = 20ms;
  config.status1_poll_divider = 5;
  PollSchedule schedule(config);
  for (int tick = 0; tick <= 5; ++tick) {
    const auto now = start + tick * 20ms;
    states[2].position_ack_update = now - 1ms;
    const auto & batch = schedule.next(states, DriverMode::CONTROL, now);
    const unsigned width = tick % 5 == 0 ? 3 : 2;
    ASSERT_EQ(batch.size(), config.motor_ids.size() * width);
    for (std::size_t i = 0; i < batch.size(); ++i) {
      EXPECT_EQ(batch[i].id, kCanIdBase + config.motor_ids[i / width]);
      EXPECT_EQ(batch[i].data[0], (std::array<int, 3>{0x9c, 0x92, 0x9a})[i % width]);
    }
  }
}

TEST(DriverCache, StatusFallbackCannotRefreshControlAcksOrAbsoluteAngle)
{
  DriverConfig config;
  config.motor_ids = {2};
  CanDriver driver(config);
  CanFrame frame;
  frame.id = kCanIdBase + 2;
  frame.data = {0xA4, 30, 0xFE, 0xFF, 4, 0, 3, 0};
  driver.process_received_frame(frame);
  const auto position = driver.motor_state(2);
  EXPECT_EQ(position.iq_or_power_raw, -2);
  EXPECT_EQ(position.position_ack_update, position.status2_update);
  EXPECT_EQ(position.torque_ack_update, PollSchedule::Clock::time_point{});
  frame.data[0] = 0xA1;
  driver.process_received_frame(frame);
  const auto torque = driver.motor_state(2);
  EXPECT_EQ(torque.torque_ack_update, torque.status2_update);
  EXPECT_GT(torque.torque_ack_update, PollSchedule::Clock::time_point{});
  frame.data[0] = 0x9C;
  frame.data[4] = 19;
  driver.process_received_frame(frame);
  const auto fallback = driver.motor_state(2);
  EXPECT_EQ(fallback.protocol_speed_dps, 19);
  EXPECT_EQ(fallback.position_ack_update, position.position_ack_update);
  EXPECT_EQ(fallback.torque_ack_update, torque.torque_ack_update);
  EXPECT_FALSE(fallback.angle_valid);
}

}  // namespace
