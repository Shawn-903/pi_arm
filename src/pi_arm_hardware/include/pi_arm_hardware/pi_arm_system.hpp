#pragma once

#include "pi_arm_hardware/backend.hpp"

#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_component_interface_params.hpp>
#include <pi_arm_interfaces/msg/hardware_state.hpp>
#include <pi_arm_interfaces/srv/manage_motor.hpp>
#include "pi_arm_hardware/torque_service.hpp"
#include <pi_arm_interfaces/srv/set_motion_armed.hpp>
#include <pi_arm_interfaces/srv/set_teaching.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include <condition_variable>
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
  pi_arm_transmission::Vector6 command_efforts_{};
  double effort_session_{0.0}, effort_sequence_{0.0};
  bool export_effort_{false};
  HardwareSample latest_sample_;
  // Only the publisher thread owns this copy.
  TorqueFeedback published_torque_;
  builtin_interfaces::msg::Time latest_sample_stamp_;
  std::mutex sample_mutex_;
  // 生命周期变更在此等待正在执行的管理/保持服务完成。
  // 力矩输出和状态发布仅尝试获取此锁，不等待管理服务的 CAN 应答。
  std::mutex service_mutex_;
  std::atomic_bool hardware_active_{false};

  std::condition_variable sample_ready_;
  bool sample_pending_{false};
  bool stop_publisher_{false};
  std::thread publisher_thread_;
  std::string node_name_{"pi_arm_hardware_services"};
  std::unique_ptr<rclcpp::Node> node_;
  std::unique_ptr<rclcpp::executors::MultiThreadedExecutor> executor_;
  std::thread executor_thread_;
  rclcpp::Publisher<pi_arm_interfaces::msg::HardwareState>::SharedPtr state_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr prediction_publisher_;
  std::vector<rclcpp::Service<ManageMotor>::SharedPtr> management_services_;
  rclcpp::Service<SetMotionArmed>::SharedPtr motion_arm_service_;
  rclcpp::Service<TorqueControl>::SharedPtr torque_service_;
};

}  // namespace pi_arm_hardware
