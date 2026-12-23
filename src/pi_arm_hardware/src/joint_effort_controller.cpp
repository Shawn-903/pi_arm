#include <controller_interface/controller_interface.hpp>
#include <pi_arm_interfaces/msg/joint_effort.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <realtime_tools/realtime_buffer.hpp>

#include <array>
#include <chrono>
#include <cstdint>
#include <memory>
#include <string>

namespace pi_arm_hardware
{
// Position and effort controllers claim disjoint command interfaces. The backend
// grants one output lease at a time and ignores commands from other sessions.
class JointEffortController final : public controller_interface::ControllerInterface
{
  using Command = pi_arm_interfaces::msg::JointEffort;
  using Result = controller_interface::return_type;
  using Callback = controller_interface::CallbackReturn;
  using Configuration = controller_interface::InterfaceConfiguration;
  realtime_tools::RealtimeBuffer<Command> buffer_;
  rclcpp::Subscription<Command>::SharedPtr subscription_;
  std::int64_t activation_ns_{0};

public:
  Configuration command_interface_configuration() const override
  {
    return {controller_interface::interface_configuration_type::INDIVIDUAL,
      {"joint_01/effort", "joint_02/effort", "joint_04/effort", "joint_05/effort",
        "joint_06/effort", "joint_09/effort", "effort_stream/session", "effort_stream/sequence"}};
  }

  Configuration state_interface_configuration() const override
  {
    return {controller_interface::interface_configuration_type::NONE, {}};
  }

  Callback on_init() override {return Callback::SUCCESS;}

  Callback on_configure(const rclcpp_lifecycle::State &) override
  {
    subscription_ = get_node()->create_subscription<Command>("~/commands", rclcpp::QoS(1),
      [this](const Command & msg) {buffer_.writeFromNonRT(msg);});
    return Callback::SUCCESS;
  }

  Callback on_activate(const rclcpp_lifecycle::State &) override
  {
    const auto names = command_interface_configuration().names;
    if (command_interfaces_.size() != names.size()) {return Callback::ERROR;}
    for (std::size_t i = 0; i < names.size(); ++i) {
      if (command_interfaces_[i].get_name() != names[i]) {return Callback::ERROR;}
    }
    activation_ns_ = get_node()->now().nanoseconds();
    return clear();
  }

  Callback on_deactivate(const rclcpp_lifecycle::State &) override {return clear();}

  Result update(const rclcpp::Time & time, const rclcpp::Duration &) override
  {
    const auto & msg = *buffer_.readFromRT();
    const auto stamp = static_cast<std::int64_t>(msg.stamp.sec) * 1000000000LL + msg.stamp.nanosec;
    const auto age = time.nanoseconds() - stamp;
    // No renewal from stored samples. The hardware checks session and sequence
    // independently, using steady time even if the ROS clock pauses.
    if (!msg.session_id || !msg.sequence || stamp <= activation_ns_ ||
      msg.stamp.nanosec >= 1000000000U || age < 0 || age > 150000000) {return Result::OK;}
    for (std::size_t i = 0; i < msg.effort_nm.size(); ++i) {
      if (!command_interfaces_[i].set_value(msg.effort_nm[i])) {return Result::ERROR;}
    }
    if (!command_interfaces_[6].set_value(static_cast<double>(msg.session_id)) ||
      !command_interfaces_[7].set_value(static_cast<double>(msg.sequence))) {return Result::ERROR;}
    return Result::OK;
  }

private:
  Callback clear()
  {
    for (auto & interface : command_interfaces_) {
      if (!interface.set_value(0.0)) {return Callback::ERROR;}
    }
    return Callback::SUCCESS;
  }
};
}  // namespace pi_arm_hardware

PLUGINLIB_EXPORT_CLASS(pi_arm_hardware::JointEffortController, controller_interface::ControllerInterface)
