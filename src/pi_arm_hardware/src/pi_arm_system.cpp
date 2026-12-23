#include "pi_arm_hardware/pi_arm_system.hpp"
#include "pi_arm_hardware/hardware_state_message.hpp"

#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <type_traits>
#include <unordered_set>
#include <utility>

namespace pi_arm_hardware
{
namespace
{

template<typename T>
T required_joint_parameter(
  const std::unordered_map<std::string, std::string> & parameters,
  const std::string & joint_name, const std::string & name)
{
  const auto found = parameters.find(name);
  if (found == parameters.end()) {
    throw std::invalid_argument(
            "joint '" + joint_name + "' is missing required ros2_control parameter '" + name +
            "'");
  }
  std::istringstream stream(found->second);
  T value{};
  if constexpr (std::is_same_v<T, bool>) {
    stream >> std::boolalpha >> value;
    if (!stream) {
      stream.clear();
      stream.str(found->second);
      int numeric = -1;
      stream >> numeric;
      if (numeric != 0 && numeric != 1) {
        throw std::invalid_argument("invalid boolean hardware parameter '" + name + "'");
      }
      value = numeric == 1;
    }
  } else {
    stream >> value;
  }
  if (!stream || !(stream >> std::ws).eof()) {
    throw std::invalid_argument(
            "joint '" + joint_name + "' has an invalid ros2_control parameter '" + name + "'");
  }
  return value;
}

template<typename T>
T parameter_or(
  const std::unordered_map<std::string, std::string> & parameters,
  const std::string & name, const T & fallback)
{
  const auto found = parameters.find(name);
  if (found == parameters.end()) {
    return fallback;
  }
  std::istringstream stream(found->second);
  T value{};
  if constexpr (std::is_same_v<T, bool>) {
    stream >> std::boolalpha >> value;
    if (!stream) {
      stream.clear();
      stream.str(found->second);
      int numeric = -1;
      stream >> numeric;
      if (numeric != 0 && numeric != 1) {
        throw std::invalid_argument("invalid boolean hardware parameter '" + name + "'");
      }
      value = numeric == 1;
    }
  } else {
    stream >> value;
  }
  if (!stream || !(stream >> std::ws).eof()) {
    throw std::invalid_argument("invalid hardware parameter '" + name + "'");
  }
  return value;
}

std::string string_parameter_or(
  const std::unordered_map<std::string, std::string> & parameters,
  const std::string & name, const std::string & fallback)
{
  const auto found = parameters.find(name);
  return found == parameters.end() ? fallback : found->second;
}

bool has_exact_interfaces(
  const std::vector<hardware_interface::InterfaceInfo> & interfaces, bool effort = false)
{
  std::unordered_set<std::string> required{
    hardware_interface::HW_IF_POSITION, hardware_interface::HW_IF_VELOCITY};
  if (effort) {required.insert(hardware_interface::HW_IF_EFFORT);}
  for (const auto & interface : interfaces) {
    if (!required.erase(interface.name)) {return false;}
  }
  return required.empty();
}

}  // namespace

PiArmSystem::~PiArmSystem()
{
  // Stopping the auxiliary node first joins the executor thread, so no service
  // callback can reach the backend once cleanup starts.
  stop_auxiliary_node();
  if (backend_) {
    backend_->cleanup();
  }
}

hardware_interface::CallbackReturn PiArmSystem::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (hardware_interface::SystemInterface::on_init(params) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }
  try {
    if (info_.joints.size() != backend_config_.joint_feedback_tolerances_rad.size()) {
      throw std::invalid_argument("pi_arm_hardware requires exactly six active joints");
    }
    joint_names_.clear();
    export_effort_ = !info_.gpios.empty();
    if (export_effort_) {
      const auto & gpio = info_.gpios.front();
      const auto & fields = gpio.command_interfaces;
      if (info_.gpios.size() != 1 || gpio.name != "effort_stream" || !gpio.state_interfaces.empty() ||
        fields.size() != 2 || fields[0].name != "session" || fields[1].name != "sequence")
      {
        throw std::invalid_argument("expected effort_stream/session and effort_stream/sequence");
      }
    }
    for (const auto & joint : info_.joints) {
      if (!has_exact_interfaces(joint.command_interfaces, export_effort_) ||
        !has_exact_interfaces(joint.state_interfaces))
      {
        throw std::invalid_argument(
                "invalid position, velocity or effort interface declaration");
      }
      joint_names_.push_back(joint.name);
    }
    parse_configuration();
    if (backend_name_ == "real" && backend_config_.allow_real_control && !export_effort_) {
      throw std::invalid_argument("writable hardware requires six effort interfaces and stream metadata");
    }

    const std::size_t joint_count = joint_names_.size();
    state_positions_.assign(joint_count, 0.0);
    state_velocities_.assign(joint_count, 0.0);
    command_positions_.assign(joint_count, 0.0);
    command_velocities_.assign(joint_count, 0.0);
    latest_sample_.positions_rad = state_positions_;
    latest_sample_.velocities_rad_s = state_velocities_;
    latest_sample_.enabled.assign(joint_count, false);
    latest_sample_.has_error.assign(joint_count, false);
    latest_sample_.in_motion.assign(joint_count, false);
    latest_sample_.fresh.assign(joint_count, false);
    latest_sample_.error_codes.assign(joint_count, 0);
    latest_sample_.ages_sec.assign(joint_count, std::numeric_limits<double>::infinity());

    if (backend_name_ == "real") {
      backend_ = std::make_unique<RealBackend>(backend_config_);
    } else if (backend_name_ == "mock") {
      backend_ = std::make_unique<MockBackend>(backend_config_);
    } else {
      throw std::invalid_argument("hardware parameter backend must be 'mock' or 'real'");
    }
    return hardware_interface::CallbackReturn::SUCCESS;
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("PiArmSystem"), "Initialization failed: %s", error.what());
    return hardware_interface::CallbackReturn::ERROR;
  }
}

void PiArmSystem::parse_configuration()
{
  const auto & parameters = info_.hardware_parameters;
  backend_name_ = string_parameter_or(parameters, "backend", "real");
  backend_config_.can_interface = string_parameter_or(parameters, "can_interface", "can0");
  backend_config_.cable_kinematics_file =
    string_parameter_or(parameters, "cable_kinematics_file", "");
  backend_config_.j2_compensation_file = string_parameter_or(parameters, "j2_compensation_file", "");
  backend_config_.calibration_file =
    string_parameter_or(parameters, "calibration_file", "");
  backend_config_.software_zero_file =
    string_parameter_or(parameters, "software_zero_file", "");
  backend_config_.allow_real_control =
    parameter_or<bool>(parameters, "allow_real_control", false);
  if (backend_config_.cable_kinematics_file.empty()) {
    throw std::invalid_argument(
            "hardware parameter 'cable_kinematics_file' must name the installed YAML file");
  }
  backend_config_.poll_interval = std::chrono::milliseconds{
    parameter_or<int>(parameters, "state_poll_interval_ms", 20)};
  backend_config_.status1_poll_divider =
    parameter_or<std::size_t>(parameters, "status1_poll_divider", 5U);
  backend_config_.moving_speed_threshold_rad_s =
    parameter_or<double>(parameters, "moving_speed_threshold_rad_s", 0.00017453292519943296);
  backend_config_.state_stale_timeout_sec =
    parameter_or<double>(parameters, "state_stale_timeout_sec", 1.0);
  node_name_ = string_parameter_or(parameters, "service_node_name", node_name_);

  if (backend_config_.poll_interval.count() <= 0 || backend_config_.status1_poll_divider == 0U ||
    backend_config_.moving_speed_threshold_rad_s < 0.0 ||
    backend_config_.state_stale_timeout_sec <= 0.0)
  {
    throw std::invalid_argument("timing and speed hardware parameters are outside valid ranges");
  }

  // Joint limits and the actuator protocol mapping come from ros2_control.
  // Cross-axis cable geometry is loaded from cable_kinematics_file.
  backend_config_.actuators.clear();
  backend_config_.joint_lower_limits_rad.clear();
  backend_config_.joint_upper_limits_rad.clear();
  backend_config_.joint_velocity_limits_rad_s.clear();
  std::unordered_set<int> motor_ids;
  for (std::size_t index = 0; index < info_.joints.size(); ++index) {
    const auto & joint = info_.joints[index];
    const auto limits = info_.limits.find(joint.name);
    if (limits == info_.limits.end() || !limits->second.has_position_limits ||
      !limits->second.has_velocity_limits || limits->second.max_velocity <= 0.0)
    {
      throw std::invalid_argument(
              "joint '" + joint.name + "' requires position and velocity limits in the URDF");
    }
    backend_config_.joint_lower_limits_rad.push_back(limits->second.min_position);
    backend_config_.joint_upper_limits_rad.push_back(limits->second.max_position);
    backend_config_.joint_feedback_tolerances_rad[index] =
      parameter_or<double>(joint.parameters, "feedback_position_tolerance_rad", 0.0);
    backend_config_.joint_velocity_limits_rad_s.push_back(limits->second.max_velocity);

    const int motor_id = required_joint_parameter<int>(joint.parameters, joint.name, "motor_id");
    if (motor_id <= 0 || motor_id > 0xFF || !motor_ids.insert(motor_id).second) {
      throw std::invalid_argument(
              "joint '" + joint.name + "' needs a unique motor_id between 1 and 255");
    }
    backend_config_.actuators.push_back(
      ActuatorConfig{
        joint.name, static_cast<std::uint8_t>(motor_id),
        required_joint_parameter<double>(
          joint.parameters, joint.name, "protocol_angle_ratio"),
        required_joint_parameter<int>(joint.parameters, joint.name, "motor_direction")});
  }
}

std::vector<hardware_interface::StateInterface> PiArmSystem::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> interfaces;
  interfaces.reserve(joint_names_.size() * 2U);
  for (std::size_t index = 0; index < joint_names_.size(); ++index) {
    interfaces.emplace_back(
      joint_names_[index], hardware_interface::HW_IF_POSITION, &state_positions_[index]);
    interfaces.emplace_back(
      joint_names_[index], hardware_interface::HW_IF_VELOCITY, &state_velocities_[index]);
  }
  return interfaces;
}

std::vector<hardware_interface::CommandInterface> PiArmSystem::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> interfaces;
  interfaces.reserve(joint_names_.size() * 2U);
  for (std::size_t index = 0; index < joint_names_.size(); ++index) {
    interfaces.emplace_back(
      joint_names_[index], hardware_interface::HW_IF_POSITION, &command_positions_[index]);
    interfaces.emplace_back(
      joint_names_[index], hardware_interface::HW_IF_VELOCITY, &command_velocities_[index]);
    if (export_effort_) {
      interfaces.emplace_back(joint_names_[index], hardware_interface::HW_IF_EFFORT, &command_efforts_[index]);
    }
  }
  if (export_effort_) {
    interfaces.emplace_back("effort_stream", "session", &effort_session_);
    interfaces.emplace_back("effort_stream", "sequence", &effort_sequence_);
  }
  return interfaces;
}

hardware_interface::CallbackReturn PiArmSystem::on_configure(
  const rclcpp_lifecycle::State &)
{
  try {
    backend_->configure();
    start_auxiliary_node();
    return hardware_interface::CallbackReturn::SUCCESS;
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("PiArmSystem"), "Configuration failed: %s", error.what());
    stop_auxiliary_node();
    if (backend_) {
      backend_->cleanup();
    }
    return hardware_interface::CallbackReturn::ERROR;
  }
}

hardware_interface::CallbackReturn PiArmSystem::on_cleanup(const rclcpp_lifecycle::State &)
{
  // Join the service executor thread before touching the backend so no manage()
  // call can run concurrently with cleanup().
  stop_auxiliary_node();
  hardware_active_.store(false);
  if (backend_) {backend_->cleanup();}
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn PiArmSystem::on_shutdown(const rclcpp_lifecycle::State & state)
{
  return on_cleanup(state);
}

hardware_interface::CallbackReturn PiArmSystem::on_error(const rclcpp_lifecycle::State & state)
{
  on_cleanup(state);
  // An initialization failure may leave no backend to configure again.
  return backend_ ? hardware_interface::CallbackReturn::SUCCESS :
         hardware_interface::CallbackReturn::FAILURE;
}

hardware_interface::CallbackReturn PiArmSystem::on_activate(const rclcpp_lifecycle::State &)
{
  std::lock_guard<std::mutex> service_lock(service_mutex_);
  try {
    backend_->activate();
    command_positions_ = state_positions_;
    command_efforts_ = {};
    effort_session_ = effort_sequence_ = 0;
    // 激活时以反馈位置和零速度初始化命令接口，作为控制器接管前的静止目标。
    command_velocities_.assign(joint_names_.size(), 0.0);
    {
      std::lock_guard<std::mutex> sample_lock(sample_mutex_);
      latest_sample_.connected = true;
    }
    hardware_active_.store(true);
    return hardware_interface::CallbackReturn::SUCCESS;
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("PiArmSystem"), "Activation failed: %s", error.what());
    return hardware_interface::CallbackReturn::ERROR;
  }
}

hardware_interface::CallbackReturn PiArmSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
  std::lock_guard<std::mutex> service_lock(service_mutex_);
  backend_->deactivate();
  hardware_active_.store(false);
  {
    std::lock_guard<std::mutex> sample_lock(sample_mutex_);
    // 停用后控制循环停止更新采样，清除缓存运动标志并将反馈标为失效。
    std::fill(
      latest_sample_.velocities_rad_s.begin(), latest_sample_.velocities_rad_s.end(), 0.0);
    std::fill(latest_sample_.in_motion.begin(), latest_sample_.in_motion.end(), false);
    std::fill(latest_sample_.fresh.begin(), latest_sample_.fresh.end(), false);
    latest_sample_.connected = false;
  }
  std::fill(state_velocities_.begin(), state_velocities_.end(), 0.0);
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type PiArmSystem::read(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  // backend 在内部协调 read() 与管理操作；控制循环直接读取后端快照。
  const auto sample_stamp = node_->now();
  HardwareSample sample;
  if (!backend_->read(sample) || sample.positions_rad.size() != joint_names_.size() ||
    sample.velocities_rad_s.size() != joint_names_.size())
  {
    return hardware_interface::return_type::ERROR;
  }
  state_positions_ = sample.positions_rad;
  state_velocities_ = sample.velocities_rad_s;
  {
    std::lock_guard<std::mutex> sample_lock(sample_mutex_);
    latest_sample_ = std::move(sample);
    latest_sample_stamp_ = sample_stamp;
    sample_pending_ = true;
  }
  sample_ready_.notify_one();
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type PiArmSystem::write(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  if (torque_service_) {
    auto & real = static_cast<RealBackend &>(*backend_);
    if (real.torque_busy()) {
      // Never wait for management RPCs or a STOP acknowledgement in the control loop.
      std::unique_lock<std::mutex> guard(service_mutex_, std::try_to_lock);
      if (guard.owns_lock()) {
        real.write_effort(command_efforts_, effort_session_, effort_sequence_);
      }
      return hardware_interface::return_type::OK;
    }
  }
  return backend_->write(command_positions_, command_velocities_) ?
         hardware_interface::return_type::OK : hardware_interface::return_type::ERROR;
}

void PiArmSystem::start_auxiliary_node()
{
  if (node_) {
    return;
  }
  published_torque_ = {};
  node_ = std::make_unique<rclcpp::Node>(node_name_);
  state_publisher_ = node_->create_publisher<pi_arm_interfaces::msg::HardwareState>(
    "/pi_arm/hardware_state", rclcpp::SensorDataQoS());
  if (!backend_config_.j2_compensation_file.empty()) {
    prediction_publisher_ = node_->create_publisher<sensor_msgs::msg::JointState>(
      "/pi_arm/predicted_joint_states", 5);
  }
  create_management_service(
    "/pi_arm/hardware/disable_motor", pi_arm_can::ManagementOperation::MOTOR_OFF);
  create_management_service(
    "/pi_arm/hardware/enable_motor", pi_arm_can::ManagementOperation::MOTOR_RUN);
  create_management_service(
    "/pi_arm/hardware/reset_motor", pi_arm_can::ManagementOperation::CLEAR_ERROR_FLAGS);
  create_management_service(
    "/pi_arm/hardware/reboot_motor", pi_arm_can::ManagementOperation::MOTOR_REBOOT);
  if (backend_config_.allow_real_control && !backend_config_.read_only) {
    if (auto * real = dynamic_cast<RealBackend *>(backend_.get())) {
      torque_service_ = node_->create_service<TorqueControl>("/pi_arm/hardware/torque",
        [this, real](const std::shared_ptr<TorqueControl::Request> req,
          std::shared_ptr<TorqueControl::Response> rsp) {
          std::lock_guard<std::mutex> guard(service_mutex_);
          handle_torque(*real, *req, *rsp);
        });
    }
  }
  teaching_service_ = node_->create_service<pi_arm_interfaces::srv::SetTeaching>(
    "/pi_arm/hardware/set_teaching",
    [this](const std::shared_ptr<pi_arm_interfaces::srv::SetTeaching::Request> request,
      std::shared_ptr<pi_arm_interfaces::srv::SetTeaching::Response> response) {
      std::lock_guard<std::mutex> service_lock(service_mutex_);
      const auto result = backend_->set_teaching(request->enabled);
      response->success = result.success; response->code = result.code; response->message = result.message;
    });
  motion_arm_service_ = node_->create_service<SetMotionArmed>(
    "/pi_arm/hardware/set_motion_armed",
    [this](
      const std::shared_ptr<SetMotionArmed::Request> request,
      std::shared_ptr<SetMotionArmed::Response> response)
    {
      std::lock_guard<std::mutex> service_lock(service_mutex_);
      const auto result = backend_->set_motion_armed(
        request->armed, request->lease_id, request->max_output_velocity, request->hold_position);
      response->success = result.success;
      response->armed = result.armed;
      response->message = result.message;
      if (!result.success && request->hold_position) {
        std::lock_guard<std::mutex> sample_lock(sample_mutex_);
        const auto & sample = latest_sample_;
        if (!sample.kinematics_valid && !sample.kinematics_error_code.empty() &&
          sample.motor_fresh.size() == joint_names_.size() &&
          std::all_of(sample.motor_fresh.begin(), sample.motor_fresh.end(), [](bool fresh) {return fresh;}))
        {
          response->message += " (" + sample.kinematics_error_code + ": " + sample.kinematics_error_message + ")";
        }
      }
      if (result.success) {
        RCLCPP_INFO(
          node_->get_logger(), "position-write gate armed=%d lease=%llu: %s",
          result.armed ? 1 : 0,
          static_cast<unsigned long long>(request->lease_id), result.message.c_str());
      } else {
        RCLCPP_WARN(
          node_->get_logger(), "position-write gate rejected armed=%d lease=%llu: %s",
          request->armed ? 1 : 0,
          static_cast<unsigned long long>(request->lease_id), response->message.c_str());
      }
    });
  // read() 只通知，不等待 DDS。发布滞后时取最新快照，避免积压旧帧。
  stop_publisher_ = false;
  sample_pending_ = false;
  publisher_thread_ = std::thread([this]() {
    while (rclcpp::ok()) {
      std::unique_lock<std::mutex> lock(sample_mutex_);
      sample_ready_.wait_for(lock, std::chrono::milliseconds(100),
        [this]() {return stop_publisher_ || sample_pending_;});
      if (stop_publisher_) {return;}
      // 停用后仍发布断连状态，运行时不重复发布旧时间戳。
      if (!sample_pending_ && hardware_active_.load()) {continue;}
      lock.unlock();
      try {
        publish_hardware_state();
      } catch (const std::exception & error) {
        if (!rclcpp::ok()) {return;}
        RCLCPP_ERROR_THROTTLE(
          node_->get_logger(), *node_->get_clock(), 1000, "State publication failed: %s", error.what());
      }
    }
  });
  executor_ = std::make_unique<rclcpp::executors::MultiThreadedExecutor>(rclcpp::ExecutorOptions(), 2);
  executor_->add_node(node_->get_node_base_interface());
  executor_thread_ = std::thread([this]() {executor_->spin();});
}

void PiArmSystem::stop_auxiliary_node() noexcept
{
  {
    std::lock_guard<std::mutex> lock(sample_mutex_);
    stop_publisher_ = true;
  }
  sample_ready_.notify_one();
  if (publisher_thread_.joinable()) {publisher_thread_.join();}
  if (executor_) {
    executor_->cancel();
  }
  if (executor_thread_.joinable()) {
    executor_thread_.join();
  }
  management_services_.clear();
  torque_service_.reset();
  teaching_service_.reset();
  motion_arm_service_.reset();
  state_publisher_.reset();
  prediction_publisher_.reset();
  if (executor_ && node_) {
    executor_->remove_node(node_->get_node_base_interface());
  }
  executor_.reset();
  node_.reset();
}

void PiArmSystem::create_management_service(
  const std::string & name, const pi_arm_can::ManagementOperation operation)
{
  management_services_.push_back(
    node_->create_service<ManageMotor>(
      name,
      [this, operation](
        const std::shared_ptr<ManageMotor::Request> request,
        std::shared_ptr<ManageMotor::Response> response)
      {
        std::lock_guard<std::mutex> service_lock(service_mutex_);
        {
          std::lock_guard<std::mutex> sample_lock(sample_mutex_);
          latest_sample_.management_operation = pi_arm_can::to_string(operation);
        }
        const auto result = backend_->manage(operation, request->motor_id);
        {
          std::lock_guard<std::mutex> sample_lock(sample_mutex_);
          latest_sample_.management_operation = "NONE";
          if (!result.success) {
            latest_sample_.error_message = result.message;
          }
        }
        response->success = result.success;
        response->code = result.code;
        response->message = result.message;
      }));
}

void PiArmSystem::publish_hardware_state()
{
  HardwareSample sample;
  builtin_interfaces::msg::Time stamp;
  {
    std::lock_guard<std::mutex> lock(sample_mutex_);
    sample = latest_sample_;
    stamp = latest_sample_stamp_;
    sample_pending_ = false;
  }
  if (!hardware_active_.load()) {
    // 停用后缓存失去实时性，发布时标为断连并清除新鲜度和运动标志。
    std::fill(sample.velocities_rad_s.begin(), sample.velocities_rad_s.end(), 0.0);
    std::fill(sample.in_motion.begin(), sample.in_motion.end(), false);
    std::fill(sample.fresh.begin(), sample.fresh.end(), false);
    std::fill(sample.motor_in_motion.begin(), sample.motor_in_motion.end(), false);
    std::fill(sample.motor_fresh.begin(), sample.motor_fresh.end(), false);
    sample.connected = false;
  }
  auto message = make_hardware_state_message(sample, joint_names_, backend_config_, stamp);
  if (torque_service_) {
    auto & real = static_cast<RealBackend &>(*backend_);
    {
      // Waiting for a management/hold ACK must never block encoder telemetry.
      std::unique_lock<std::mutex> guard(service_mutex_, std::try_to_lock);
      if (guard.owns_lock()) {published_torque_ = real.torque_feedback();}
    }
    append_torque_state(message, sample, backend_config_, real, published_torque_);
  }
  if (prediction_publisher_ && sample.connected && sample.calibrated && sample.kinematics_valid &&
    sample.fresh.size() == 6 && std::all_of(sample.fresh.begin(), sample.fresh.end(),
      [](bool fresh) {return fresh;}))
  {
    sensor_msgs::msg::JointState prediction;
    prediction.header.stamp = stamp;
    prediction.name = joint_names_;
    prediction.position = sample.positions_rad;
    prediction_publisher_->publish(prediction);
  }
  state_publisher_->publish(std::move(message));
}

}  // namespace pi_arm_hardware

PLUGINLIB_EXPORT_CLASS(pi_arm_hardware::PiArmSystem, hardware_interface::SystemInterface)
