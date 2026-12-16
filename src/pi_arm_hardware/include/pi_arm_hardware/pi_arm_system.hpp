#pragma once

#include "pi_arm_hardware/backend.hpp"

#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_component_interface_params.hpp>
#include <pi_arm_interfaces/msg/hardware_state.hpp>
#include <pi_arm_interfaces/srv/manage_motor.hpp>
#include <pi_arm_interfaces/srv/set_motion_armed.hpp>
#include <pi_arm_interfaces/srv/set_teaching.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include <atomic>

namespace pi_arm_hardware
{

class PiArmSystem final : public hardware_interface::SystemInterface
{
public:
  ~PiArmSystem() override;

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_shutdown(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_error(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  using ManageMotor = pi_arm_interfaces::srv::ManageMotor;
  rclcpp::Service<pi_arm_interfaces::srv::SetTeaching>::SharedPtr teaching_service_;
  using SetMotionArmed = pi_arm_interfaces::srv::SetMotionArmed;

  void parse_configuration();
  void start_auxiliary_node();
  void stop_auxiliary_node() noexcept;
  void publish_hardware_state();
  void create_management_service(
    const std::string & name, pi_arm_can::ManagementOperation operation);

  BackendConfig backend_config_;
  std::unique_ptr<Backend> backend_;
  std::string backend_name_;
  std::vector<std::string> joint_names_;
  std::vector<double> state_positions_;
  std::vector<double> state_velocities_;
  std::vector<double> command_positions_;
  std::vector<double> command_velocities_;
  HardwareSample latest_sample_;
  builtin_interfaces::msg::Time latest_sample_stamp_;
  std::mutex sample_mutex_;
  // 生命周期变更在此等待正在执行的管理/保持服务完成。
  // 此锁用于服务与生命周期回调；控制循环通过快照锁和后端同步机制共享数据。
  std::mutex service_mutex_;
  std::atomic_bool hardware_active_{false};

  double state_publish_rate_hz_{10.0};
  std::string node_name_{"pi_arm_hardware_services"};
  std::unique_ptr<rclcpp::Node> node_;
  std::unique_ptr<rclcpp::executors::MultiThreadedExecutor> executor_;
  std::thread executor_thread_;
  rclcpp::Publisher<pi_arm_interfaces::msg::HardwareState>::SharedPtr state_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr prediction_publisher_;
  rclcpp::CallbackGroup::SharedPtr state_group_;
  rclcpp::TimerBase::SharedPtr state_timer_;
  std::vector<rclcpp::Service<ManageMotor>::SharedPtr> management_services_;
  rclcpp::Service<SetMotionArmed>::SharedPtr motion_arm_service_;
};

}  // namespace pi_arm_hardware
