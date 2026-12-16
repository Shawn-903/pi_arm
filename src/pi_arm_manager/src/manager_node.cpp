#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "moveit/move_group_interface/move_group_interface.hpp"
#include "moveit_msgs/srv/get_position_ik.hpp"
#include "pi_arm_interfaces/action/direct_move.hpp"
#include "pi_arm_interfaces/action/move_j.hpp"
#include "pi_arm_interfaces/action/move_js.hpp"
#include "pi_arm_interfaces/action/move_l.hpp"
#include "pi_arm_interfaces/msg/hardware_state.hpp"
#include "pi_arm_interfaces/msg/robot_state.hpp"
#include "pi_arm_interfaces/msg/task_state.hpp"
#include "pi_arm_interfaces/srv/manage_motor.hpp"
#include "pi_arm_interfaces/srv/control_session.hpp"
#include "pi_arm_interfaces/srv/preview_motion.hpp"
#include "pi_arm_interfaces/srv/set_motion_armed.hpp"
#include "pi_arm_interfaces/srv/set_teaching.hpp"
#include "pi_arm_interfaces/srv/stop_motion.hpp"
#include "pi_arm_manager/management_gate.hpp"
#include "pi_arm_manager/arrival_check.hpp"
#include "pi_arm_manager/direct_move_validation.hpp"
#include "trajectory_preparation.hpp"
#include "pi_arm_transmission/config_loader.hpp"
#include "pi_arm_transmission/cable_kinematics.hpp"
#include "hardware_interface/component_parser.hpp"
#include "pi_arm_manager/motion_stop_reason.hpp"
#include "pi_arm_manager/state_aggregator.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"

using namespace std::chrono_literals;

namespace pi_arm_manager
{
namespace
{

// MoveL / goal-reject TCP caps (SI). Keep numerically aligned with
// pi_arm_moveit_config/config/pilz_cartesian_limits.yaml used by move_group Pilz.
constexpr double kMaxTransVelMps = 0.2;              // 200 mm/s
constexpr double kMaxTransAccMps2 = 0.2;             // 200 mm/s²
constexpr double kMaxRotVelRadps = 0.3490658503988659;       // 20 deg/s
// Pilz-style derived rotational acceleration for goal validation / logging only.
constexpr double kMaxRotAccRadps2 = kMaxTransAccMps2 / kMaxTransVelMps * kMaxRotVelRadps;

constexpr const char * kOmplPipeline = "ompl";
constexpr const char * kPilzPipeline = "pilz_industrial_motion_planner";
constexpr const char * kOmplPlanner = "RRTConnectkConfigDefault";
constexpr const char * kPilzLinPlanner = "LIN";

double clamp_scaling(double value)
{
  // Leave headroom under URDF limits so TOTP/JTC interpolation does not
  // command velocities that barely exceed max_velocity.
  return std::min(value, 0.95);
}

}  // namespace

class ManagerNode : public rclcpp::Node
{
public:
  using MoveJ = pi_arm_interfaces::action::MoveJ;
  using MoveJs = pi_arm_interfaces::action::MoveJs;
  using MoveL = pi_arm_interfaces::action::MoveL;
  using DirectMove = pi_arm_interfaces::action::DirectMove;
  using Follow = control_msgs::action::FollowJointTrajectory;
  using GoalHandleMoveJ = rclcpp_action::ServerGoalHandle<MoveJ>;
  using GoalHandleMoveJs = rclcpp_action::ServerGoalHandle<MoveJs>;
  using GoalHandleMoveL = rclcpp_action::ServerGoalHandle<MoveL>;
  using GoalHandleDirect = rclcpp_action::ServerGoalHandle<DirectMove>;

  ManagerNode()
  : Node("pi_arm_manager"),
    linear_velocity_limit_(kMaxTransVelMps),
    linear_acceleration_limit_(kMaxTransAccMps2),
    angular_velocity_limit_(kMaxRotVelRadps),
    angular_acceleration_limit_(kMaxRotAccRadps2)
  {
    hardware_timeout_ = declare_parameter("hardware_timeout_sec", 1.0);
    operation_timeout_ = declare_parameter("operation_timeout_sec", 5.0);
    control_lease_timeout_ = declare_parameter("control_lease_timeout_sec", 3.0);
    if (!std::isfinite(control_lease_timeout_) || control_lease_timeout_ <= 0.5) {
      throw std::runtime_error("control lease timeout must exceed 0.5 seconds");
    }
    controller_instance_id_ = std::to_string(
      std::chrono::system_clock::now().time_since_epoch().count());
    motion_timeout_ = declare_parameter("motion_timeout_sec", 120.0);
    still_velocity_ = declare_parameter(
      "still_velocity_rad_s", 0.00017453292519943296);
    goal_position_tolerance_ = declare_parameter("goal_position_tolerance_deg", 0.2) * M_PI / 180.0;
    arrival_stable_time_ = declare_parameter("arrival_stable_time_sec", 0.5);
    arrival_span_ = declare_parameter("arrival_max_span_deg", 0.03) * M_PI / 180.0;
    arrival_drift_ = declare_parameter("arrival_max_drift_deg_s", 0.02) * M_PI / 180.0;
    arrival_timeout_ = declare_parameter("arrival_timeout_sec", 10.0);
    if (!std::isfinite(goal_position_tolerance_) || goal_position_tolerance_ <= 0.0 ||
      !std::isfinite(arrival_stable_time_) || arrival_stable_time_ <= 0.0 ||
      !std::isfinite(arrival_span_) || arrival_span_ <= 0.0 ||
      !std::isfinite(arrival_drift_) || arrival_drift_ <= 0.0 ||
      !std::isfinite(arrival_timeout_) || arrival_timeout_ <= arrival_stable_time_) {
      throw std::runtime_error("invalid arrival verification parameters");
    }
    state_rate_ = declare_parameter("state_publish_rate_hz", 10.0);
    if (!std::isfinite(hardware_timeout_) || hardware_timeout_ <= 0.0 ||
      !std::isfinite(operation_timeout_) || operation_timeout_ <= 0.0 ||
      !std::isfinite(motion_timeout_) || motion_timeout_ <= 0.0 ||
      !std::isfinite(still_velocity_) || still_velocity_ < 0.0 ||
      !std::isfinite(state_rate_) || state_rate_ <= 0.0)
    {
      throw std::runtime_error("invalid manager timeout, stationary velocity or state rate");
    }
    follow_action_name_ = declare_parameter(
      "follow_joint_trajectory_action",
      std::string("/joint_trajectory_controller/follow_joint_trajectory"));

    task_.status = pi_arm_interfaces::msg::TaskState::IDLE;
    task_.message = "idle";
    hardware_sub_ = create_subscription<pi_arm_interfaces::msg::HardwareState>(
      declare_parameter("hardware_state_topic", std::string("/pi_arm/hardware_state")), rclcpp::SensorDataQoS(),
      std::bind(&ManagerNode::hardware_callback, this, std::placeholders::_1));
    state_pub_ = create_publisher<pi_arm_interfaces::msg::RobotState>(
      "/pi_arm/state", rclcpp::QoS(10).reliable().transient_local());

    service_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    control_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    motor_reply_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    motor_reply_executor_.add_callback_group(motor_reply_group_, get_node_base_interface());
    control_service_ = create_service<pi_arm_interfaces::srv::ControlSession>(
      "/pi_arm/control_session",
      std::bind(&ManagerNode::control_session, this, std::placeholders::_1,
      std::placeholders::_2), rclcpp::ServicesQoS(), control_group_);
    control_timer_ = create_wall_timer(100ms, [this] {
        std::string expired;
        {
          std::lock_guard<std::mutex> lock(command_mutex_);
          if (!control_token_.empty() && std::chrono::steady_clock::now() >= control_deadline_) {
            expired = control_token_;
          }
        }
        if (!expired.empty()) {request_stop(MotionStopReason::STOP_SERVICE, expired);}
      }, control_group_);
    // Reentrant group so worker threads can wait_for() action futures without
    // starving against the default MutuallyExclusive group (timers/subscriptions).
    action_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    enable_client_ = create_client<pi_arm_interfaces::srv::ManageMotor>(
      "/pi_arm/hardware/enable_motor", rclcpp::ServicesQoS(), motor_reply_group_);
    disable_client_ = create_client<pi_arm_interfaces::srv::ManageMotor>(
      "/pi_arm/hardware/disable_motor", rclcpp::ServicesQoS(), motor_reply_group_);
    reset_client_ = create_client<pi_arm_interfaces::srv::ManageMotor>(
      "/pi_arm/hardware/reset_motor", rclcpp::ServicesQoS(), motor_reply_group_);
    motion_arm_client_ = create_client<pi_arm_interfaces::srv::SetMotionArmed>(
      "/pi_arm/hardware/set_motion_armed", rclcpp::ServicesQoS(), service_group_);
    reboot_client_ = create_client<pi_arm_interfaces::srv::ManageMotor>(
      "/pi_arm/hardware/reboot_motor", rclcpp::ServicesQoS(), motor_reply_group_);
    teaching_client_ = create_client<pi_arm_interfaces::srv::SetTeaching>(
      "/pi_arm/hardware/set_teaching", rclcpp::ServicesQoS(), service_group_);
    teaching_service_ = create_service<pi_arm_interfaces::srv::SetTeaching>(
      "/pi_arm/set_teaching",
      [this](const std::shared_ptr<pi_arm_interfaces::srv::SetTeaching::Request> request,
        std::shared_ptr<pi_arm_interfaces::srv::SetTeaching::Response> response) {
        std::lock_guard<std::mutex> command_lock(command_mutex_);
        if (shutting_down_.load()) {
          response->code = 2003; response->message = "manager shutting down"; return;
        }
        pi_arm_interfaces::msg::HardwareState h;
        pi_arm_interfaces::msg::TaskState t;
        {std::lock_guard<std::mutex> lock(state_mutex_); h = hardware_; t = task_;
          if ((now() - last_hardware_time_).seconds() > hardware_timeout_) {h.connected = false;}}
        const auto decision = decide_motor_recovery(h, aggregate_state(h, t),
          task_claimed_.load() || !control_token_.empty() || preview_active_.load() || h.axis_test_active,
          raw_still_frames_.load() >= 3, 0);
        if (!decision.allowed || h.commissioning || h.motion_stop_pending || h.motion_stop_failed) {
          response->success = false; response->code = 2001;
          response->message = "drag teaching requires idle, fresh stationary feedback and confirmed stop";
          return;
        }
        if (!teaching_client_->wait_for_service(std::chrono::duration<double>(operation_timeout_))) {
          response->success = false; response->code = 2002; response->message = "teaching service unavailable"; return;
        }
        auto future = teaching_client_->async_send_request(request);
        if (future.wait_for(std::chrono::duration<double>(operation_timeout_)) != std::future_status::ready) {
          response->success = false; response->code = 2002; response->message = "teaching service timeout; inspect feedback"; return;
        }
        *response = *future.get();
      });
    follow_client_ = rclcpp_action::create_client<Follow>(
      this, follow_action_name_, action_group_);

    enable_service_ = make_management_service(
      "/pi_arm/enable_motor", enable_client_, Operation::ENABLE);
    disable_service_ = make_management_service(
      "/pi_arm/disable_motor", disable_client_, Operation::DISABLE);
    reset_service_ = make_management_service(
      "/pi_arm/reset_motor", reset_client_, Operation::RESET);
    reboot_service_ = make_management_service(
      "/pi_arm/reboot_motor", reboot_client_, Operation::REBOOT);
    stop_service_ = create_service<pi_arm_interfaces::srv::StopMotion>(
      "/pi_arm/stop_motion",
      std::bind(
        &ManagerNode::stop_callback, this, std::placeholders::_1,
        std::placeholders::_2), rclcpp::ServicesQoS(), service_group_);

    const auto period = std::chrono::duration<double>(1.0 / std::max(1.0, state_rate_));
    state_timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::milliseconds>(period),
      std::bind(&ManagerNode::publish_state, this), action_group_);

    RCLCPP_INFO(
      get_logger(),
      "MoveL TCP caps (compile-time): max_trans_vel=%.6f m/s max_trans_acc=%.6f m/s2 "
      "max_rot_vel=%.6f rad/s derived_rot_acc=%.6f rad/s2",
      linear_velocity_limit_, linear_acceleration_limit_,
      angular_velocity_limit_, angular_acceleration_limit_);
  }

  void initialize()
  {
    move_group_ = std::make_unique<moveit::planning_interface::MoveGroupInterface>(
      shared_from_this(), "pi_arm");
    move_group_->setEndEffectorLink("tool0");
    load_joint_limits();
    ik_client_ = create_client<moveit_msgs::srv::GetPositionIK>(
      "/compute_ik", rclcpp::ServicesQoS(), service_group_);
    preview_service_ = create_service<pi_arm_interfaces::srv::PreviewMotion>(
      "/pi_arm/preview_motion",
      std::bind(&ManagerNode::preview_motion, this, std::placeholders::_1, std::placeholders::_2),
      rclcpp::ServicesQoS(), service_group_);

    movej_server_ = rclcpp_action::create_server<MoveJ>(
      this, "/pi_arm/movej",
      std::bind(&ManagerNode::goal_movej, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&ManagerNode::cancel_movej, this, std::placeholders::_1),
      std::bind(&ManagerNode::accept_movej, this, std::placeholders::_1));
    movejs_server_ = rclcpp_action::create_server<MoveJs>(
      this, "/pi_arm/movejs",
      std::bind(&ManagerNode::goal_movejs, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&ManagerNode::cancel_movejs, this, std::placeholders::_1),
      std::bind(&ManagerNode::accept_movejs, this, std::placeholders::_1));
    movel_server_ = rclcpp_action::create_server<MoveL>(
      this, "/pi_arm/movel",
      std::bind(&ManagerNode::goal_movel, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&ManagerNode::cancel_movel, this, std::placeholders::_1),
      std::bind(&ManagerNode::accept_movel, this, std::placeholders::_1));
    direct_server_ = rclcpp_action::create_server<DirectMove>(
      this, "/pi_arm/direct_move",
      std::bind(&ManagerNode::goal_direct, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&ManagerNode::cancel_direct, this, std::placeholders::_1),
      std::bind(&ManagerNode::accept_direct, this, std::placeholders::_1));
  }

  // Runs in the context's pre-shutdown callback, while the executor and ROS
  // clients can still deliver stop/cancel acknowledgements and action results.
  void prepare_shutdown()
  {
    bool motion_active = false;
    {
      std::lock_guard<std::mutex> lock(command_mutex_);
      if (shutting_down_.exchange(true)) {return;}
      std::lock_guard<std::mutex> worker_lock(worker_mutex_);
      motion_active = !control_token_.empty() || task_claimed_.load() || pending_workers_ != 0 ||
        std::any_of(action_workers_.begin(), action_workers_.end(),
          [](auto & worker) {return worker.wait_for(0s) != std::future_status::ready;});
    }
    RCLCPP_INFO(get_logger(), "manager shutdown: draining active motion=%d before ROS shutdown",
      motion_active ? 1 : 0);
    try {
      // 活动运动在退出前释放租约；空闲和预览直接清理各自资源。
      if (motion_active && !request_stop(MotionStopReason::NODE_SHUTDOWN)) {
        shutdown_failed_.store(true);
      }
    } catch (const std::exception & error) {
      shutdown_failed_.store(true);
      RCLCPP_ERROR(get_logger(), "shutdown stop failed: %s", error.what());
    }
    shutdown_stop_ready_.store(true);
    std::vector<std::future<void>> workers;
    {
      std::unique_lock<std::mutex> lock(worker_mutex_);
      // A goal can be claimed just before shutdown and reach its accepted
      // callback afterwards. Include that worker before draining the list.
      worker_ready_.wait(lock, [this] {return pending_workers_ == 0;});
      workers.swap(action_workers_);
    }
    for (auto & worker : workers) {worker.get();}
    while (preview_active_.load()) {std::this_thread::sleep_for(10ms);}
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::duration<double>(operation_timeout_);
    // A timed-out worker may already have exited while its goal acceptance is
    // still in flight. Give that callback time to cancel the late goal too.
    while (pending_goal_responses_.load() != 0 && std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(10ms);
    }
    if (pending_goal_responses_.load() != 0) {
      shutdown_failed_.store(true);
      RCLCPP_ERROR(get_logger(), "shutdown goal acceptance still unconfirmed");
    }
    drain_cancellations();
    RCLCPP_INFO(get_logger(), "manager shutdown: workers and requests drained, confirmed=%d",
      shutdown_failed_.load() ? 0 : 1);
  }

  bool shutdown_confirmed() const {return !shutdown_failed_.load();}

  void release_resources()
  {
    // MoveGroupInterface owns a shared node and its own callback thread.
    // Break that ownership cycle only after action workers/executor callbacks exit.
    move_group_.reset();
  }

private:
  enum class Operation {ENABLE, DISABLE, RESET, REBOOT};

  static bool valid_output_speed(double speed)
  {
    return std::isfinite(speed) && (speed == 0.0 || (speed >= 0.002908882086657216 && speed <= kMaxRotVelRadps));
  }

  static double resolved_output_speed(double speed)
  {
    if (!valid_output_speed(speed)) {throw std::runtime_error("invalid output speed ceiling");}
    return speed == 0.0 ? kMaxRotVelRadps : speed;
  }

  pi_arm_transmission::CableMotion::History motion_history(
    const pi_arm_interfaces::msg::HardwareState & state) const
  {
    if (!j2_ && !cable_->parameters().has_backlash()) {return {};}
    if (state.model_output_positions_rad.size() != 6 || state.positions.size() != 6) {return {};}
    pi_arm_transmission::Vector6 output{}, joints{};
    std::copy_n(state.model_output_positions_rad.begin(), 6, output.begin());
    std::copy_n(state.positions.begin(), 6, joints.begin());
    return pi_arm_transmission::CableMotion(*cable_, j2_.get()).from_feedback(output, joints);
  }

  std::vector<double> direct_targets(const DirectMove::Goal & request,
    const pi_arm_interfaces::msg::HardwareState & feedback) const
  {
    if (!request.output_space) {return request.positions;}
    const std::vector<std::string> names{
      "joint_01", "joint_02", "joint_04", "joint_05", "joint_06", "joint_09"};
    if (request.joint_names != names || request.positions.size() != 6U) {
      throw std::runtime_error("output target requires six canonical axes");
    }
    pi_arm_transmission::Vector6 output{}, joint{};
    std::copy(request.positions.begin(), request.positions.end(), output.begin());
    const auto history = motion_history(feedback);
    const pi_arm_transmission::CableMotion motion(*cable_, j2_.get(), history);
    if (j2_ && !history.valid) {throw std::runtime_error("CAN2 feedback unavailable");}
    if (!cable_->check_output_position_limits(output) ||
      !motion.output_to_joint_position(output, joint)) {
      throw std::runtime_error("output target outside limits or inverse domain");
    }
    std::vector<double> result(joint.begin(), joint.end());
    validate_direct_positions(joint_limits_, names, result, "output target inverse");
    return result;
  }

  pi_arm_interfaces::msg::HardwareState preview_start()
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if ((now() - last_hardware_time_).seconds() > hardware_timeout_ ||
      !hardware_.connected || !hardware_.kinematics_valid ||
      hardware_.joint_names.size() != 6 || hardware_.positions.size() != 6 ||
      hardware_.fresh.size() != 6 || hardware_.motor_fresh.size() != 6 ||
      !std::all_of(hardware_.fresh.begin(), hardware_.fresh.end(), [](bool v) {return v;}) ||
      !std::all_of(hardware_.motor_fresh.begin(), hardware_.motor_fresh.end(), [](bool v) {return v;})) {
      throw std::runtime_error("preview requires fresh complete joint feedback");
    }
    const bool verified = position_hold_ && position_hold_->from_arrival();
    if (verified ? current_state_locked() != pi_arm_interfaces::msg::RobotState::READY :
      (hardware_.velocities.size() != 6 ||
      !std::all_of(hardware_.velocities.begin(), hardware_.velocities.end(),
        [this](double v) {return std::isfinite(v) && std::abs(v) <= still_velocity_;}))) {
      throw std::runtime_error("preview requires stationary feedback");
    }
    validate_direct_positions(joint_limits_, hardware_.joint_names, hardware_.positions, "preview start", true);
    return hardware_;
  }

  void preview_motion(
    const std::shared_ptr<pi_arm_interfaces::srv::PreviewMotion::Request> request,
    std::shared_ptr<pi_arm_interfaces::srv::PreviewMotion::Response> response)
  {
    // 预览与运动互斥使用 MoveGroupInterface；取得使用权后释放 command_mutex_，再等待规划。
    {
      std::lock_guard<std::mutex> lock(command_mutex_);
      if (shutting_down_.load()) {
        response->code = 2003; response->message = "manager shutting down"; return;
      }
      if (task_claimed_.load() || !control_token_.empty() || preview_active_.exchange(true)) {
        response->code = 2003;
        response->message = "motion or preview already active";
        return;
      }
    }
    struct Release {std::atomic_bool & flag; ~Release() {flag.store(false);}} release{preview_active_};
    try {
      const auto start = preview_start();
      response->joint_names = start.joint_names;
      response->start_positions = start.positions;
      auto & trajectory = response->trajectory;
      trajectory.joint_names = start.joint_names;
      const auto & mode = request->mode;
      if (mode != "joint" && mode != "output" && mode != "ik" && mode != "lin") {
        throw std::runtime_error("unknown preview mode");
      }
      const auto output_speed = resolved_output_speed(request->max_output_velocity);
      if (mode == "joint" || mode == "output") {
        DirectMove::Goal goal;
        goal.joint_names = start.joint_names;
        goal.positions = request->positions;
        goal.output_space = mode == "output";
        response->target_positions = direct_targets(goal, start);
        validate_direct_positions(joint_limits_, start.joint_names, response->target_positions, "preview target");
        if (!valid_joint_goal(start.joint_names, response->target_positions, request->max_velocity)) {
          throw std::runtime_error("invalid joint speed");
        }
        double duration = 0.1;
        for (size_t i = 0; i < 6; ++i) {
          duration = std::max(duration,
            std::abs(response->target_positions[i] - start.positions[i]) / request->max_velocity);
        }
        trajectory_msgs::msg::JointTrajectoryPoint end;
        end.positions = response->target_positions;
        end.time_from_start = trajectory_duration(duration);
        trajectory.points.push_back(end);
        response->message = "DirectMove joint interpolation; no collision planning";
      } else {
        const auto & p = request->target;
        const auto & q = p.orientation;
        const double norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
        if (!std::isfinite(p.position.x) || !std::isfinite(p.position.y) ||
          !std::isfinite(p.position.z) || !std::isfinite(norm) || std::abs(norm - 1.0) > 1e-5) {
          throw std::runtime_error("invalid base_link/tool0 target pose");
        }
        if (mode == "ik") {
          auto ik = std::make_shared<moveit_msgs::srv::GetPositionIK::Request>();
          ik->ik_request.group_name = "pi_arm";
          ik->ik_request.ik_link_name = "tool0";
          ik->ik_request.avoid_collisions = true;
          ik->ik_request.pose_stamped.header.frame_id = "base_link";
          ik->ik_request.pose_stamped.pose = p;
          ik->ik_request.robot_state.joint_state.name = start.joint_names;
          ik->ik_request.robot_state.joint_state.position = start.positions;
          for (size_t i = 0; i < 6; ++i) {
            const auto & bound = joint_limits_.at(start.joint_names[i]);
            ik->ik_request.robot_state.joint_state.position[i] =
              std::clamp(start.positions[i], bound.lower, bound.upper);
          }
          ik->ik_request.timeout.sec = 2;
          if (!ik_client_->wait_for_service(1s)) {throw std::runtime_error("IK service unavailable");}
          auto future = ik_client_->async_send_request(ik);
          if (future.wait_for(4s) != std::future_status::ready) {
            ik_client_->remove_pending_request(future);
            throw std::runtime_error("IK timeout");
          }
          const auto result = future.get();
          if (result->error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
            throw std::runtime_error("IK failed: " + std::to_string(result->error_code.val));
          }
          const auto & joints = result->solution.joint_state;
          for (const auto & name : start.joint_names) {
            const auto found = std::find(joints.name.begin(), joints.name.end(), name);
            if (found == joints.name.end()) {throw std::runtime_error("incomplete IK result");}
            response->target_positions.push_back(joints.position.at(std::distance(joints.name.begin(), found)));
          }
          response->message = "IK endpoint with scene collision check; not a path";
        } else {
          if (!std::isfinite(request->max_linear_velocity) || request->max_linear_velocity <= 0 ||
            request->max_linear_velocity > linear_velocity_limit_ ||
            !std::isfinite(request->max_linear_acceleration) || request->max_linear_acceleration <= 0 ||
            request->max_linear_acceleration > linear_acceleration_limit_ ||
            !std::isfinite(request->max_angular_velocity) || request->max_angular_velocity <= 0 ||
            request->max_angular_velocity > angular_velocity_limit_) {
            throw std::runtime_error("invalid Cartesian speed/acceleration");
          }
          move_group_->clearPoseTargets();
          move_group_->setPlanningPipelineId(kPilzPipeline);
          move_group_->setPlannerId(kPilzLinPlanner);
          move_group_->setPoseReferenceFrame("base_link");
          move_group_->setPoseTarget(p, "tool0");
          move_group_->setMaxVelocityScalingFactor(clamp_scaling(std::min(
              request->max_linear_velocity / linear_velocity_limit_,
              request->max_angular_velocity / angular_velocity_limit_)));
          move_group_->setMaxAccelerationScalingFactor(clamp_scaling(
              request->max_linear_acceleration / linear_acceleration_limit_));
          prepare_planning_start(start);
          moveit::planning_interface::MoveGroupInterface::Plan plan;
          const auto code = plan_motion(plan);
          move_group_->clearPoseTargets();
          if (code != moveit::core::MoveItErrorCode::SUCCESS) {
            throw std::runtime_error("LIN planning failed: " + std::to_string(code.val));
          }
          trajectory = plan.trajectory.joint_trajectory;
          if (trajectory.points.empty()) {throw std::runtime_error("empty LIN trajectory");}
          response->target_positions = trajectory.points.back().positions;
          response->message = "Pilz LIN path; execution will replan from current feedback";
        }
      }
      validate_direct_positions(joint_limits_, start.joint_names, response->target_positions, "preview inverse");
      for (size_t i = 0; i < start.joint_names.size(); ++i) {
        const auto & bound = joint_limits_.at(start.joint_names[i]);
        response->target_positions[i] = std::clamp(response->target_positions[i], bound.lower, bound.upper);
      }
      pi_arm_transmission::Vector6 target{}, output{};
      std::copy(response->target_positions.begin(), response->target_positions.end(), target.begin());
      const pi_arm_transmission::CableMotion motion(*cable_, j2_.get(), motion_history(start));
      if (!motion.joint_to_output_position(target, output) || !cable_->check_output_position_limits(output)) {
        throw std::runtime_error("preview output limit exceeded");
      }
      response->output_positions.assign(output.begin(), output.end());
      moveit::core::RobotState model(move_group_->getRobotModel());
      model.setToDefaultValues();
      const auto fk = [&model, &start](const std::vector<double> & positions) {
          for (size_t i = 0; i < 6; ++i) {model.setVariablePosition(start.joint_names[i], positions[i]);}
          model.update();
          const auto & transform = model.getGlobalLinkTransform("tool0");
          geometry_msgs::msg::Pose pose;
          pose.position.x = transform.translation().x();
          pose.position.y = transform.translation().y();
          pose.position.z = transform.translation().z();
          Eigen::Quaterniond q(transform.rotation());
          pose.orientation.x = q.x(); pose.orientation.y = q.y();
          pose.orientation.z = q.z(); pose.orientation.w = q.w();
          return pose;
        };
      response->target_pose = fk(response->target_positions);
      if (!trajectory.points.empty()) {
        response->output_positions[1] = prepare_trajectory(trajectory, output_speed, start);
        const auto original = trajectory.points;
        trajectory.points.clear();
        const double duration = rclcpp::Duration(original.back().time_from_start).seconds();
        // 按 JTC 各段的位置线性插值采样，使显示路径与执行轨迹对应。
        size_t segment = 0;
        for (int sample = 0; sample <= 200; ++sample) {
          const double t = duration * sample / 200.0;
          while (segment + 1 < original.size() &&
            rclcpp::Duration(original[segment].time_from_start).seconds() < t) {++segment;}
          const double before_t = segment == 0 ? 0.0 :
            rclcpp::Duration(original[segment - 1].time_from_start).seconds();
          const auto & before = segment == 0 ? start.positions : original[segment - 1].positions;
          const double after_t = rclcpp::Duration(original[segment].time_from_start).seconds();
          const double u = std::clamp((t - before_t) / std::max(1e-9, after_t - before_t), 0.0, 1.0);
          trajectory_msgs::msg::JointTrajectoryPoint point;
          for (size_t i = 0; i < 6; ++i) {
            const auto & limits = joint_limits_.at(start.joint_names[i]);
            const double value = before[i] + u * (original[segment].positions[i] - before[i]);
            point.positions.push_back(std::clamp(value, limits.lower, limits.upper));
          }
          point.time_from_start = rclcpp::Duration::from_seconds(t);
          response->tcp_path.push_back(fk(point.positions).position);
          trajectory.points.push_back(point);
        }
      }
      const auto end = preview_start();
      if (end.joint_names != start.joint_names) {throw std::runtime_error("preview feedback order changed");}
      for (size_t i = 0; i < 6; ++i) {
        if (std::abs(end.positions[i] - start.positions[i]) > goal_position_tolerance_) {
          throw std::runtime_error("preview start changed; calculate again");
        }
      }
      response->success = true;
    } catch (const std::exception & error) {
      *response = pi_arm_interfaces::srv::PreviewMotion::Response();
      response->code = 2002;
      response->message = error.what();
    }
  }

  pi_arm_interfaces::msg::HardwareState hardware_snapshot()
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return hardware_;
  }

  void prepare_planning_start(const pi_arm_interfaces::msg::HardwareState & feedback)
  {
    const auto & names = feedback.joint_names;
    const auto & positions = feedback.positions;
    validate_direct_positions(joint_limits_, names, positions, "planning start", true);
    moveit::core::RobotState start(move_group_->getRobotModel());
    start.setToDefaultValues();
    for (size_t i = 0; i < names.size(); ++i) {
      const auto & bound = joint_limits_.at(names[i]);
      start.setVariablePosition(names[i], std::clamp(positions[i], bound.lower, bound.upper));
    }
    start.update();
    move_group_->setStartState(start);
  }

  double prepare_trajectory(trajectory_msgs::msg::JointTrajectory & trajectory, double output_speed,
    const pi_arm_interfaces::msg::HardwareState & feedback)
  {
    validate_timed_trajectory(trajectory);
    if (trajectory.joint_names != feedback.joint_names) {
      throw std::runtime_error("trajectory requires canonical complete joint order");
    }
    const auto history = motion_history(feedback);
    if (j2_ && !history.valid) {throw std::runtime_error("missing J2 feedback for trajectory");}
    return retime_trajectory(trajectory, feedback.positions, joint_limits_, *cable_,
      protocol_ratios_, output_speed, j2_.get(), history);
    trajectory.header.stamp = rclcpp::Time(0, 0, get_clock()->get_clock_type());
  }

  // Reads position/velocity bounds from the robot model (URDF) and acceleration
  // bounds from the robot_description_planning joint limits that the launch
  // file loads from joint_limits.yaml. Called once before the action servers
  // are created; joint_limits_ is read-only afterwards.
  void load_joint_limits()
  {
    const auto controls = hardware_interface::parse_control_resources_from_urdf(
      get_parameter("robot_description").as_string());
    if (controls.size() != 1U) {throw std::runtime_error("expected one hardware configuration");}
    const auto & control = controls.front();
    if (control.joints.size() != 6U) {throw std::runtime_error("expected six actuator mappings");}
    for (size_t i = 0; i < 6; ++i) {
      feedback_order_.push_back(control.joints[i].name);
      motor_order_.push_back(std::stoi(control.joints[i].parameters.at("motor_id")));
      protocol_ratios_[i] = std::stod(control.joints[i].parameters.at("protocol_angle_ratio"));
      if (!std::isfinite(protocol_ratios_[i]) || protocol_ratios_[i] <= 0.0) {
        throw std::runtime_error("invalid protocol angle ratio");
      }
    }
    const auto & cable_file = control.hardware_parameters.at("cable_kinematics_file");
    cable_ = std::make_unique<pi_arm_transmission::CableKinematics>(
      pi_arm_transmission::load_cable_kinematics_config(cable_file));
    cable_model_name_ = std::filesystem::path(cable_file).filename().string();
    const auto profile = control.hardware_parameters.find("j2_compensation_file");
    if (profile != control.hardware_parameters.end()) {
      j2_ = pi_arm_transmission::load_j2_prediction(profile->second);
    }
    const auto robot_model = move_group_->getRobotModel();
    joint_limits_.clear();
    max_joint_velocity_limit_ = 0.0;
    max_joint_acceleration_limit_ = 0.0;
    for (const auto & name : move_group_->getActiveJoints()) {
      const auto * joint_model = robot_model->getJointModel(name);
      if (joint_model == nullptr || joint_model->getVariableBounds().empty()) {
        throw std::runtime_error("robot model has no bounds for joint " + name);
      }
      const auto & bounds = joint_model->getVariableBounds().front();
      if (!bounds.position_bounded_ || !bounds.velocity_bounded_ ||
        bounds.max_velocity_ <= 0.0)
      {
        throw std::runtime_error(
                "URDF must provide position and velocity limits for joint " + name);
      }
      if (!bounds.acceleration_bounded_ || bounds.max_acceleration_ <= 0.0) {
        throw std::runtime_error(
                "joint " + name + " has no acceleration limit; load joint_limits.yaml "
                "under the robot_description_planning namespace");
      }
      JointLimits limits;
      limits.lower = bounds.min_position_;
      limits.upper = bounds.max_position_;
      limits.velocity = bounds.max_velocity_;
      limits.acceleration = bounds.max_acceleration_;
      for (const auto & joint : control.joints) {
        if (joint.name == name && joint.parameters.count("feedback_position_tolerance_rad")) {
          limits.feedback_tolerance = std::stod(joint.parameters.at("feedback_position_tolerance_rad"));
          if (!std::isfinite(limits.feedback_tolerance) || limits.feedback_tolerance < 0.0) {
            throw std::runtime_error("invalid feedback tolerance");
          }
        }
      }
      joint_limits_.emplace(name, limits);
      max_joint_velocity_limit_ = std::max(max_joint_velocity_limit_, limits.velocity);
      max_joint_acceleration_limit_ = std::max(max_joint_acceleration_limit_, limits.acceleration);
    }
    if (joint_limits_.empty()) {
      throw std::runtime_error("planning group pi_arm has no active joints");
    }
  }

  double min_velocity_limit(const std::vector<std::string> & names) const
  {
    double limit = max_joint_velocity_limit_;
    for (const auto & name : names) {
      const auto found = joint_limits_.find(name);
      if (found == joint_limits_.end()) {
        return 0.0;
      }
      limit = std::min(limit, found->second.velocity);
    }
    return limit;
  }

  double min_acceleration_limit(const std::vector<std::string> & names) const
  {
    double limit = max_joint_acceleration_limit_;
    for (const auto & name : names) {
      const auto found = joint_limits_.find(name);
      if (found == joint_limits_.end()) {
        return 0.0;
      }
      limit = std::min(limit, found->second.acceleration);
    }
    return limit;
  }

  rclcpp::Service<pi_arm_interfaces::srv::ManageMotor>::SharedPtr make_management_service(
    const std::string & name,
    const rclcpp::Client<pi_arm_interfaces::srv::ManageMotor>::SharedPtr & client,
    Operation operation)
  {
    return create_service<pi_arm_interfaces::srv::ManageMotor>(
      name,
      [this, client, operation, name](
        const std::shared_ptr<pi_arm_interfaces::srv::ManageMotor::Request> request,
        std::shared_ptr<pi_arm_interfaces::srv::ManageMotor::Response> response)
      {
        std::lock_guard<std::mutex> command_lock(command_mutex_);
        if (shutting_down_.load()) {
          response->code = 2003; response->message = "manager shutting down"; return;
        }
        pi_arm_interfaces::msg::HardwareState hardware_snapshot;
        pi_arm_interfaces::msg::TaskState task_snapshot;
        {
          std::lock_guard<std::mutex> state_lock(state_mutex_);
          hardware_snapshot = hardware_;
          task_snapshot = task_;
          if ((now() - last_hardware_time_).seconds() > hardware_timeout_) {
            hardware_snapshot.connected = false;
          }
        }
        const auto state = aggregate_state(hardware_snapshot, task_snapshot);
        const bool still = (operation != Operation::ENABLE ?
          raw_still_frames_.load() : still_frames_.load()) >= 3;
        const bool task_claimed = task_claimed_.load() || !control_token_.empty();
        bool allowed = false;
        int rejection_code = 2001;
        std::string rejection_message = "operation rejected by robot state";
        if (operation == Operation::ENABLE || operation == Operation::DISABLE) {
          const auto decision = decide_motor_power_operation(
            operation == Operation::ENABLE ?
            MotorPowerOperation::ENABLE : MotorPowerOperation::DISABLE,
            hardware_snapshot, state, task_claimed, still, request->motor_id);
          if (decision.already_satisfied) {
            response->success = true;
            response->code = decision.code;
            response->message = decision.message;
            RCLCPP_INFO(
              get_logger(), "service %s idempotent: motor_id=%d message=%s",
              name.c_str(), request->motor_id, response->message.c_str());
            return;
          }
          allowed = decision.allowed;
          rejection_code = decision.code;
          rejection_message = decision.message;
        } else if (operation == Operation::RESET) {
          const auto decision = decide_motor_clear_errors(hardware_snapshot,
              task_claimed || preview_active_.load(), request->motor_id);
          allowed = decision.allowed;
          rejection_code = decision.code;
          rejection_message = decision.message;
        } else {
          const auto decision = decide_motor_recovery(hardware_snapshot, state,
              task_claimed || preview_active_.load(), still, request->motor_id);
          allowed = decision.allowed;
          rejection_code = decision.code;
          rejection_message = decision.message;
          if (operation == Operation::REBOOT && request->motor_id <= 0) {
            allowed = false;
            rejection_code = 1004;
            rejection_message = "reboot requires one explicit motor_id";
          }
        }
        if (!allowed) {
          response->success = false;
          response->code = rejection_code;
          response->message = rejection_message;
          RCLCPP_WARN(
            get_logger(),
            "service %s REJECTED: motor_id=%d state=%s still=%d task_claimed=%d",
            name.c_str(), request->motor_id, state_name(state),
            still ? 1 : 0, task_claimed ? 1 : 0);
          return;
        }
        if (!client->wait_for_service(std::chrono::duration<double>(operation_timeout_))) {
          response->success = false;
          response->code = 2002;
          response->message = "hardware service unavailable";
          RCLCPP_ERROR(
            get_logger(), "service %s FAILED: hardware backend unavailable", name.c_str());
          return;
        }
        auto future = client->async_send_request(request);
        // The command lock serializes these calls. Process the hardware reply on
        // this worker even when other executor threads are waiting for that lock.
        if (motor_reply_executor_.spin_until_future_complete(
            future, std::chrono::duration<double>(operation_timeout_)) !=
          rclcpp::FutureReturnCode::SUCCESS)
        {
          client->remove_pending_request(future);
          response->success = false;
          response->code = 2002;
          response->message = "hardware service timeout";
          RCLCPP_ERROR(
            get_logger(), "service %s FAILED: hardware backend timeout", name.c_str());
          return;
        }
        *response = *future.get();
        if (response->success) {
          RCLCPP_INFO(
            get_logger(), "service %s ok: motor_id=%d message=%s",
            name.c_str(), request->motor_id, response->message.c_str());
        } else {
          RCLCPP_WARN(
            get_logger(), "service %s backend failed: motor_id=%d code=%d message=%s",
            name.c_str(), request->motor_id, response->code, response->message.c_str());
        }
      },
      rclcpp::ServicesQoS(), control_group_);
  }

  std::uint64_t active_task_id()
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return task_.task_id;
  }

  bool set_motion_armed(
    const bool armed, std::uint64_t lease_id, const std::string & stage,
    double max_output_velocity = 0.0, bool hold_position = false, std::string * detail = nullptr,
    std::chrono::steady_clock::time_point deadline = std::chrono::steady_clock::time_point::max(),
    bool explicit_stop = false)
  {
    // Serialize arm/release RPCs, including scope guards racing with Stop.
    std::lock_guard<std::mutex> gate_lock(motion_gate_mutex_);
    const bool requested_hold = hold_position;
    if (armed && (stop_requested_.load() || shutting_down_.load())) {
      if (detail) {*detail = "stop or shutdown in progress";}
      return false;
    }
    if (!armed && stop_requested_.load()) {
      if (holds_position_on_stop(stop_reason_.load()) && lease_id != 0U) {
        lease_id = 0U;
        hold_position = true;
      } else if (!holds_position_on_stop(stop_reason_.load()) &&
        stop_reason_.load() != MotionStopReason::NONE)
      {
        lease_id = 0U;
        hold_position = false;
      }
    }
    // 取消回调与轨迹清理可能晚于停止服务。保持失败后仅允许显式重试，避免再次取点。
    if (armed || explicit_stop) {failed_hold_.reset();}
    const bool capture = !armed && hold_position && lease_id == 0U;
    const auto capture_task = capture ? active_task_id() : 0U;
    if (capture && failed_hold_ && failed_hold_->first == capture_task) {
      if (detail) {*detail = failed_hold_->second;}
      return false;
    }
    const auto remaining = [this, deadline]() {
        const auto left = std::chrono::duration<double>(deadline - std::chrono::steady_clock::now());
        return std::chrono::duration<double>(std::clamp(left.count(), 0.0, operation_timeout_));
      };
    if (!motion_arm_client_->wait_for_service(remaining()) || std::chrono::steady_clock::now() >= deadline)
    {
      RCLCPP_ERROR(
        get_logger(), "motion gate service unavailable at %s", stage.c_str());
      if (detail) {*detail = "hardware motion service unavailable";}
      if (shutting_down_.load()) {shutdown_failed_.store(true);}
      return false;
    }
    auto request = std::make_shared<pi_arm_interfaces::srv::SetMotionArmed::Request>();
    request->armed = armed;
    request->hold_position = hold_position;
    request->max_output_velocity = max_output_velocity;
    request->lease_id = lease_id;
    if (capture) {capture_task_id_.store(capture_task);}
    auto future = motion_arm_client_->async_send_request(request);
    if (future.wait_for(remaining()) != std::future_status::ready)
    {
      if (capture) {failed_hold_.emplace(capture_task, "hardware motion service response timed out");}
      RCLCPP_ERROR(get_logger(), "motion gate timeout at %s", stage.c_str());
      if (detail) {*detail = "hardware motion service response timed out";}
      motion_arm_client_->remove_pending_request(future);
      if (shutting_down_.load()) {shutdown_failed_.store(true);}
      return false;
    }
    const auto response = future.get();
    if (detail) {*detail = response->message;}
    if (!response->success || response->armed != armed) {
      if (capture) {failed_hold_.emplace(capture_task, response->message);}
      if (detail && response->success) {*detail = "hardware motion gate returned an unexpected armed state";}
      RCLCPP_ERROR(
        get_logger(), "motion gate rejected at %s: success=%d armed=%d message=%s",
        stage.c_str(), response->success ? 1 : 0, response->armed ? 1 : 0,
        response->message.c_str());
      if (shutting_down_.load()) {shutdown_failed_.store(true);}
      return false;
    }
    RCLCPP_INFO(
      get_logger(), "motion gate armed=%d lease=%llu at %s: %s",
      armed ? 1 : 0, static_cast<unsigned long long>(lease_id), stage.c_str(),
      response->message.c_str());
    if (requested_hold && !hold_position) {
      if (detail) {*detail = "fault stop acknowledged; position hold NOT confirmed";}
      return false;
    }
    return true;
  }

  void hardware_callback(const pi_arm_interfaces::msg::HardwareState::SharedPtr message)
  {
    const auto received = now();
    const rclcpp::Time stamp(
      message->stamp.sec >= 0 && message->stamp.nanosec < 1000000000U ?
      message->stamp : builtin_interfaces::msg::Time{}, get_clock()->get_clock_type());
    const double age = (received - stamp).seconds();
    if (age < 0.0 || age > hardware_timeout_) {invalidate_feedback(*message);}
    const bool complete_motion_state =
      !message->joint_names.empty() &&
      message->velocities.size() == message->joint_names.size() &&
      message->moving.size() == message->joint_names.size() &&
      message->fresh.size() == message->joint_names.size() &&
      std::all_of(message->fresh.begin(), message->fresh.end(), [](bool v) {return v;});
    const bool no_motion = complete_motion_state &&
      !std::any_of(message->moving.begin(), message->moving.end(), [](bool v) {return v;}) &&
      std::all_of(
      message->velocities.begin(), message->velocities.end(),
      [this](double v) {return std::isfinite(v) && std::abs(v) <= still_velocity_;});
    still_frames_.store(no_motion ? std::min(3, still_frames_.load() + 1) : 0);
    // Joint feedback can be invalid when cable inversion fails. Power-off
    // relies on the independent, fresh motor motion flags in that case.
    const bool raw_still = message->connected && complete_raw_motor_state(*message) &&
      std::all_of(message->motor_fresh.begin(), message->motor_fresh.end(),
      [](bool fresh) {return fresh;}) &&
      std::none_of(message->motor_moving.begin(), message->motor_moving.end(),
      [](bool moving) {return moving;});
    raw_still_frames_.store(raw_still ? std::min(3, raw_still_frames_.load() + 1) : 0);
    MotionStopReason hardware_stop_reason = MotionStopReason::NONE;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (position_hold_ && hardware_.calibration_id != message->calibration_id) {
        if (hold_in_session_) {position_hold_->fail("calibration changed during hold");}
        else {position_hold_.reset();}
      }
      hardware_ = *message;
      last_hardware_time_ = std::min(received, stamp);
      if (task_claimed_.load() && task_.joint_names == hardware_.joint_names &&
        task_.target_positions.size() == hardware_.positions.size()) {
        task_.position_errors.clear();
        for (size_t i = 0; i < task_.target_positions.size(); ++i) {
          task_.position_errors.push_back(task_.target_positions[i] - hardware_.positions[i]);
        }
      }
      const auto state = aggregate_state(hardware_, task_);
      if (arrival_window_ || position_hold_) {observe_position_locked(state);}
      if (task_claimed_.load()) {
        // 保持核验失败已由硬件层关闭指令入口。不能把该回报再变成一次释放位置环的故障停止。
        // 通信、使能和电机故障仍独立处理。
        const bool stop_feedback = capture_task_id_.load() == task_.task_id &&
          hardware_.motion_stop_failed && raw_feedback_healthy(hardware_) &&
          hardware_.calibrated && hardware_.kinematics_valid && !hardware_.motion_stop_pending &&
          !hardware_.control_permitted && hardware_.driver_mode == "MONITORING";
        if (!stop_feedback) {hardware_stop_reason = motion_stop_reason_for_robot_state(state);}
        if (hardware_stop_reason == MotionStopReason::NONE && hardware_.rejected_motion_lease != 0U &&
          hardware_.rejected_motion_lease == task_.task_id &&
          task_.status == pi_arm_interfaces::msg::TaskState::RUNNING &&
          motion_stop_priority(stop_reason_.load()) < motion_stop_priority(MotionStopReason::COMMAND_REJECTED))
        {
          task_.message = hardware_.diagnostic;
          hardware_stop_reason = MotionStopReason::COMMAND_REJECTED;
        }
      }
    }
    if (hardware_stop_reason != MotionStopReason::NONE) {
      RCLCPP_WARN(
        get_logger(),
        "stopping active task due to hardware state change: %s",
        motion_stop_reason_name(hardware_stop_reason));
      request_stop(hardware_stop_reason, "", nullptr,
        hardware_stop_reason == MotionStopReason::COMMAND_REJECTED ? message->rejected_motion_lease : 0U);
    }
  }

  uint8_t current_state_locked()
  {
    const double age = (now() - last_hardware_time_).seconds();
    if (age < 0.0 || age > hardware_timeout_) {
      return pi_arm_interfaces::msg::RobotState::DISCONNECTED;
    }
    const bool verified = position_hold_ && position_hold_->settled() &&
      hardware_.motor_ages_sec.size() == ArrivalWindow::axes &&
      age + *std::max_element(hardware_.motor_ages_sec.begin(), hardware_.motor_ages_sec.end()) <=
      std::min(hardware_timeout_, ArrivalWindow::max_gap_sec);
    const auto state = aggregate_state(hardware_, task_, verified);
    using State = pi_arm_interfaces::msg::RobotState;
    if (state == State::READY && position_hold_ && position_hold_->from_arrival() && !verified) {
      return State::RUNNING;
    }
    return state;
  }

  static void invalidate_feedback(pi_arm_interfaces::msg::HardwareState & hardware)
  {
    hardware.connected = false;
    hardware.kinematics_valid = false;
    hardware.control_permitted = false;
    hardware.motor_test_permitted = false;
    hardware.joint_test_permitted = false;
    std::fill(hardware.fresh.begin(), hardware.fresh.end(), false);
    std::fill(hardware.motor_fresh.begin(), hardware.motor_fresh.end(), false);
  }

  struct WindowFailure
  {
    std::uint64_t task_id;
    const char * stage;
    std::string reason;
    ArrivalWindow window;
  };

  void publish_state()
  {
    pi_arm_interfaces::msg::RobotState message;
    std::vector<WindowFailure> failures;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      failures.swap(window_failures_);
      message.hardware = hardware_;
      message.task = task_;
      message.state = current_state_locked();
      if (position_hold_) {message.hold_error = position_hold_->error();}
    }
    message.stamp = now();
    message.controller_instance_id = controller_instance_id_;
    message.cable_model_name = cable_model_name_;
    message.j2_compensation_enabled = static_cast<bool>(j2_);
    message.backlash_compensation_enabled = cable_->parameters().has_backlash();
    if (message.state == pi_arm_interfaces::msg::RobotState::DISCONNECTED) {
      invalidate_feedback(message.hardware);
    }
    message.state_name = state_name(message.state);
    state_pub_->publish(message);
    // 反馈回调只保留快照，日志格式化和写盘均在状态锁外执行。
    for (const auto & failure : failures) {
      std::ostringstream trace;
      trace << "settling_window controller=" << controller_instance_id_
            << " task=" << failure.task_id << " stage=" << failure.stage
            << " reason=" << failure.reason << " still_rad_s=" << still_velocity_;
      failure.window.write_trace(trace);
      RCLCPP_WARN(get_logger(), "%s", trace.str().c_str());
    }
  }

  void control_session(
    const std::shared_ptr<pi_arm_interfaces::srv::ControlSession::Request> request,
    std::shared_ptr<pi_arm_interfaces::srv::ControlSession::Response> response)
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    response->controller_instance_id = controller_instance_id_;
    const auto now = std::chrono::steady_clock::now();
    response->code = 2003;
    response->message = "control session unavailable or expired";
    if (shutting_down_.load()) {return;}
    std::lock_guard<std::mutex> state_lock(state_mutex_);
    if (request->operation == "acquire") {
      if (!control_token_.empty() || task_claimed_.load() || preview_active_.load() ||
        current_state_locked() != pi_arm_interfaces::msg::RobotState::READY) {return;}
      // 手动步进每次都创建新会话。只交接已验证的保持窗口，令牌每次重新生成。
      if (!position_hold_) {
        position_hold_.emplace(new_arrival_window(), hardware_.joint_names, hardware_.positions);
      }
      observe_position_locked();
      if (!position_hold_) {return;}
      if (!position_hold_->error().empty()) {
        response->message = position_hold_->error();
        position_hold_.reset();
        return;
      }
      hold_in_session_ = true;
      control_token_ = controller_instance_id_ + ":" + std::to_string(++control_generation_);
    } else if (request->token.empty() || request->token != control_token_ ||
      now >= control_deadline_)
    {
      return;
    } else {
      if (position_hold_) {
        observe_position_locked();
        if (!position_hold_->error().empty()) {
          response->code = 2001;
          response->message = position_hold_->error();
          return;
        }
      }
      if (request->operation == "release") {
        if (task_claimed_.load()) {response->message = "motion is still active"; return;}
        hold_in_session_ = false;
        if (position_hold_ && !position_hold_->from_arrival()) {position_hold_.reset();}
        control_token_.clear();
      } else if (request->operation != "renew") {
        response->code = 1004; response->message = "invalid control operation"; return;
      }
    }
    control_deadline_ = now + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(control_lease_timeout_));
    response->success = true; response->code = 0;
    response->message = "ok"; response->token = control_token_;
  }

  bool claim_goal(const std::string & command, const std::string & token)
  {
    std::lock_guard<std::mutex> command_lock(command_mutex_);
    if (shutting_down_.load()) {return false;}
    if (token != control_token_ || (!control_token_.empty() &&
      std::chrono::steady_clock::now() >= control_deadline_)) {return false;}
    if (preview_active_.load()) {
      RCLCPP_WARN(get_logger(), "motion rejected while read-only preview is calculating");
      return false;
    }
    std::unique_lock<std::mutex> state_lock(state_mutex_);
    if (position_hold_) {
      observe_position_locked();
      if (!position_hold_ || !position_hold_->error().empty()) {return false;}
    }
    const auto state = current_state_locked();
    if (state != pi_arm_interfaces::msg::RobotState::READY) {
      RCLCPP_WARN(
        get_logger(), "%s REJECTED: robot not READY (state=%s still_frames=%d task_claimed=%d)",
        command.c_str(), state_name(state), still_frames_.load(),
        task_claimed_.load() ? 1 : 0);
      return false;
    }
    bool expected = false;
    if (!task_claimed_.compare_exchange_strong(expected, true)) {
      RCLCPP_WARN(
        get_logger(), "%s REJECTED: another task is already claimed", command.c_str());
      return false;
    }
    begin_task_locked(command);
    const uint64_t task_id = task_.task_id;
    state_lock.unlock();
    RCLCPP_INFO(
      get_logger(), "%s ACCEPTED: task_id=%lu",
      command.c_str(), static_cast<unsigned long>(task_id));
    {std::lock_guard<std::mutex> lock(worker_mutex_); ++pending_workers_;}
    return true;
  }

  void begin_task_locked(const std::string & command)
  {
    stop_requested_.store(false);
    stop_reason_.store(MotionStopReason::NONE);
    still_frames_.store(0);
    position_hold_.reset();
    hold_in_session_ = !control_token_.empty();
    capture_task_id_.store(0U);
    task_.task_id = next_task_id_.fetch_add(1);
    task_.command = command;
    task_.status = pi_arm_interfaces::msg::TaskState::RUNNING;
    task_.progress = 0.0F;
    task_.code = 0;
    task_.message = "running";
    task_.joint_names.clear();
    task_.target_positions.clear();
    task_.position_errors.clear();
    task_.goal_position_tolerance = goal_position_tolerance_;
    task_.arrival_state = "planning";
  }

  void finish_task(uint8_t status, int32_t code, const std::string & message)
  {
    uint64_t task_id = 0;
    std::string command;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      task_id = task_.task_id;
      command = task_.command;
      task_.status = status;
      if (status != pi_arm_interfaces::msg::TaskState::SUCCEEDED) {position_hold_.reset();}
      task_.progress = status == pi_arm_interfaces::msg::TaskState::SUCCEEDED ? 1.0F : task_.progress;
      task_.code = code;
      task_.message = message;
      if (status == pi_arm_interfaces::msg::TaskState::SUCCEEDED) {task_.arrival_state = "reached";}
      else if (status == pi_arm_interfaces::msg::TaskState::CANCELED) {task_.arrival_state = "canceled";}
      else if (status == pi_arm_interfaces::msg::TaskState::FAILED &&
        task_.arrival_state != "not_reached") {task_.arrival_state = "failed";}
      task_claimed_.store(false);
    }
    if (status == pi_arm_interfaces::msg::TaskState::SUCCEEDED) {
      RCLCPP_INFO(
        get_logger(), "task finished ok: id=%lu cmd=%s",
        static_cast<unsigned long>(task_id), command.c_str());
    } else if (status == pi_arm_interfaces::msg::TaskState::CANCELED) {
      RCLCPP_WARN(
        get_logger(), "task canceled: id=%lu cmd=%s message=%s",
        static_cast<unsigned long>(task_id), command.c_str(), message.c_str());
    } else {
      RCLCPP_ERROR(
        get_logger(), "task failed: id=%lu cmd=%s code=%d message=%s",
        static_cast<unsigned long>(task_id), command.c_str(), code, message.c_str());
    }
  }

  ArrivalWindow new_arrival_window() const
  {
    return ArrivalWindow(arrival_stable_time_, goal_position_tolerance_, arrival_span_, arrival_drift_);
  }

  SettlingFeedback settling_feedback_locked() const
  {
    const auto & hw = hardware_;
    SettlingFeedback result;
    result.still_speed = still_velocity_;
    const auto joint = std::find(hw.moving.begin(), hw.moving.end(), true);
    if (joint != hw.moving.end()) {
      result.moving_joint = static_cast<int>(joint - hw.moving.begin()) + 1;
    }
    for (std::size_t i = 0; i < ArrivalWindow::axes; ++i) {
      result.motors[i].moving = hw.motor_moving[i];
      result.motors[i].id = hw.motor_ids[i];
      result.motors[i].position = hw.raw_output_positions_rad[i];
    }
    // 从实测关节速度还原输出轴速度。用反解雅可比的最大增益约束该轴对所有关节的影响。
    pi_arm_transmission::Vector6 q{}, dq{}, speeds{};
    std::copy(hw.positions.begin(), hw.positions.end(), q.begin());
    std::copy(hw.velocities.begin(), hw.velocities.end(), dq.begin());
    if (!cable_) {return result;}
    const pi_arm_transmission::CableMotion motion(*cable_, j2_.get(), motion_history(hw));
    if (!motion.joint_to_output_velocity(q, dq, speeds)) {return result;}
    for (std::size_t i = 0; i < ArrivalWindow::axes; ++i) {
      pi_arm_transmission::Vector6 unit{}, mapped{};
      unit[i] = 1.0;
      if (!motion.output_to_joint_velocity(q, unit, mapped)) {continue;}
      auto & motor = result.motors[i];
      motor.speed = speeds[i];
      for (const double value : mapped) {
        motor.joint_gain = std::max(motor.joint_gain, std::abs(value));
      }
    }
    return result;
  }

  // 硬件回调同时服务到位和保持，避免遗漏两次状态发布之间的短时超差。
  void observe_position_locked()
  {
    observe_position_locked(aggregate_state(hardware_, task_));
  }

  void observe_position_locked(uint8_t state)
  {
    const bool watching = position_hold_ && position_hold_->error().empty();
    using State = pi_arm_interfaces::msg::RobotState;
    if (state != State::READY && state != State::RUNNING) {
      if (arrival_window_) {arrival_window_->reset("hardware unavailable during arrival");}
      if (watching) {position_hold_->fail("hardware unavailable during hold");}
    } else {
      update_position_locked();
    }
    if (watching && !position_hold_->error().empty()) {
      if (!hold_in_session_) {
        // 空闲时断流、失能或故障使原参考作废。恢复后重新走首次准入检查。
        position_hold_.reset();
      } else {
        window_failures_.push_back({task_.task_id, "hold", position_hold_->error(), position_hold_->window()});
      }
    }
  }

  void update_position_locked()
  {
    const auto & hw = hardware_;
    const auto valid = [](const auto & flags) {
        return flags.size() == ArrivalWindow::axes &&
               std::all_of(flags.begin(), flags.end(), [](bool value) {return value;});
      };
    const auto invalidate = [this]() {
        if (arrival_window_) {arrival_window_->reset();}
        if (position_hold_) {position_hold_->fail("invalid or stale hold feedback");}
      };
    if (!hw.connected || !hw.calibrated || !hw.kinematics_valid || !hw.control_permitted ||
      hw.motion_stop_failed || hw.motion_stop_pending ||
      hw.joint_names != feedback_order_ || hw.motor_ids != motor_order_ ||
      hw.raw_output_positions_rad.size() != ArrivalWindow::axes ||
      !std::all_of(hw.raw_output_positions_rad.begin(), hw.raw_output_positions_rad.end(),
        [](double value) {return std::isfinite(value);}) ||
      !valid(hw.fresh) || !valid(hw.motor_fresh) || !valid(hw.enabled) || !valid(hw.motor_enabled) ||
      hw.positions.size() != ArrivalWindow::axes || hw.velocities.size() != ArrivalWindow::axes ||
      hw.moving.size() != ArrivalWindow::axes || hw.motor_moving.size() != ArrivalWindow::axes ||
      hw.motor_ages_sec.size() != ArrivalWindow::axes ||
      !std::all_of(hw.motor_ages_sec.begin(), hw.motor_ages_sec.end(),
        [](double age) {return std::isfinite(age) && age >= 0.0;}))
    {
      invalidate();
      return;
    }
    const auto stamp = rclcpp::Time(hw.stamp, get_clock()->get_clock_type());
    const double transit = (now() - stamp).seconds();
    const double oldest = *std::max_element(hw.motor_ages_sec.begin(), hw.motor_ages_sec.end());
    if (transit < 0.0 || transit + oldest > std::min(hardware_timeout_, ArrivalWindow::max_gap_sec)) {
      invalidate();
      return;
    }
    const auto feedback = settling_feedback_locked();
    if (arrival_window_) {
      if (hw.joint_names != task_.joint_names) {arrival_window_->reset(); return;}
      arrival_window_->update(stamp.seconds(), oldest, task_.position_errors, hw.velocities,
        false, feedback);
    }
    if (position_hold_) {
      position_hold_->update(stamp.seconds(), oldest, hw.joint_names, hw.positions,
        hw.velocities, feedback, !hold_in_session_ && !task_claimed_.load());
    }
  }

  bool wait_arrival(
    std::chrono::steady_clock::time_point deadline, std::string & blocker, bool & hold_failed)
  {
    std::unique_lock<std::mutex> lock(state_mutex_);
    task_.arrival_state = "settling";
    arrival_window_.emplace(new_arrival_window());
    std::optional<rclcpp::Time> retained_at;
    while (rclcpp::ok() && !stop_requested_.load() && std::chrono::steady_clock::now() < deadline) {
      if ((now() - last_hardware_time_).seconds() > std::min(hardware_timeout_, ArrivalWindow::max_gap_sec)) {
        arrival_window_->reset();
      }
      if (arrival_window_->settled() &&
        (!retained_at || last_hardware_time_ > *retained_at))
      {
        observe_position_locked();
        if (arrival_window_->settled()) {
          if (!retained_at) {
            // 保持应答后复核一帧新反馈，沿用原窗口和截止时刻。
            const auto id = task_.task_id;
            lock.unlock();
            const bool retained = set_motion_armed(false, id, "trajectory/hold", 0.0, true, &blocker, deadline);
            retained_at = now();
            lock.lock();
            if (!retained) {hold_failed = std::chrono::steady_clock::now() < deadline; break;}
            continue;
          }
          position_hold_.emplace(std::move(*arrival_window_), task_.joint_names, task_.target_positions);
          arrival_window_.reset();
          return true;
        }
      }
      lock.unlock();
      std::this_thread::sleep_for(20ms);
      lock.lock();
    }
    if (!hold_failed) {
      blocker = !arrival_window_->settled() ? arrival_window_->blocker() :
        "no fresh feedback after hold";
    }
    if (!stop_requested_.load()) {
      window_failures_.push_back({task_.task_id, "arrival", blocker, std::move(*arrival_window_)});
    }
    arrival_window_.reset();
    task_.arrival_state = "not_reached";
    return false;
  }

  std::string arrival_error(const std::string & stage)
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    std::ostringstream text;
    text << "GOAL_NOT_REACHED (" << stage << "), tolerance=" << goal_position_tolerance_ * 180.0 / M_PI << "deg; errors:";
    if (task_.position_errors.empty()) {text << " feedback unavailable";}
    for (size_t i = 0; i < task_.position_errors.size(); ++i) {
      text << " J" << i + 1 << "=" << task_.position_errors[i] * 180.0 / M_PI << "deg";
    }
    return text.str();
  }

  bool valid_joint_goal(
    const std::vector<std::string> & names, const std::vector<double> & positions,
    double velocity) const
  {
    if (names.empty() || names.size() != positions.size() ||
      !std::isfinite(velocity) || velocity <= 0.0 ||
      !std::all_of(positions.begin(), positions.end(), [](double v) {return std::isfinite(v);}))
    {
      return false;
    }
    for (size_t i = 0; i < names.size(); ++i) {
      const auto found = joint_limits_.find(names[i]);
      if (names[i].empty() ||
        found == joint_limits_.end() ||
        !pi_arm_transmission::within_joint_bounds(positions[i], found->second.lower, found->second.upper) ||
        velocity > found->second.velocity + 1e-6 ||
        std::find(names.begin() + static_cast<std::ptrdiff_t>(i + 1), names.end(), names[i]) !=
        names.end())
      {
        return false;
      }
    }
    return true;
  }

  bool valid_trajectory(const trajectory_msgs::msg::JointTrajectory & trajectory)
  {
    const auto & names = trajectory.joint_names;
    if (names.empty() || trajectory.points.empty() || trajectory.points.size() > 50000U) {
      return false;
    }
    std::vector<double> previous_positions;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (names != hardware_.joint_names || hardware_.joint_names.empty() ||
        hardware_.positions.size() != hardware_.joint_names.size())
      {
        return false;
      }
      previous_positions = hardware_.positions;
    }
    const double start_velocity_limit = min_velocity_limit(names);
    if (start_velocity_limit <= 0.0) {return false;}
    for (size_t i = 0; i < names.size(); ++i) {
      const auto & bound = joint_limits_.at(names[i]);
      if (!pi_arm_transmission::within_joint_bounds(previous_positions[i],
        bound.lower, bound.upper, bound.feedback_tolerance)) {return false;}
    }
    std::vector<double> velocity_limits(names.size(), 0.0);
    std::vector<double> acceleration_limits(names.size(), 0.0);
    for (std::size_t index = 0; index < names.size(); ++index) {
      const auto & limits = joint_limits_.at(names[index]);
      velocity_limits[index] = limits.velocity;
      acceleration_limits[index] = limits.acceleration;
    }

    int64_t previous_time = 0;
    std::vector<double> previous_segment_velocity(names.size(), 0.0);
    bool have_segment_velocity = false;
    for (const auto & point : trajectory.points) {
      const auto & stamp = point.time_from_start;
      if (stamp.sec < 0 || stamp.nanosec >= 1000000000U) {return false;}
      const int64_t time = int64_t{stamp.sec} * 1000000000 + stamp.nanosec;
      const double dt = static_cast<double>(time - previous_time) * 1e-9;
      if (dt <= 0.0 ||
        !valid_joint_goal(names, point.positions, start_velocity_limit))
      {
        return false;
      }
      if ((!point.velocities.empty() && point.velocities.size() != names.size()) ||
        (!point.accelerations.empty() && point.accelerations.size() != names.size()))
      {
        return false;
      }
      std::vector<double> segment_velocity(names.size(), 0.0);
      for (std::size_t index = 0; index < names.size(); ++index) {
        segment_velocity[index] =
          (point.positions[index] - previous_positions[index]) / dt;
        if (std::abs(segment_velocity[index]) > velocity_limits[index] + 1e-6 ||
          (!point.velocities.empty() &&
          (!std::isfinite(point.velocities[index]) ||
          std::abs(point.velocities[index]) > velocity_limits[index] + 1e-6)) ||
          (!point.accelerations.empty() &&
          (!std::isfinite(point.accelerations[index]) ||
          std::abs(point.accelerations[index]) > acceleration_limits[index] + 1e-6)))
        {
          return false;
        }
        if (have_segment_velocity &&
          std::abs(segment_velocity[index] - previous_segment_velocity[index]) / dt >
          acceleration_limits[index] + 1e-6)
        {
          return false;
        }
      }
      previous_positions = point.positions;
      previous_segment_velocity = std::move(segment_velocity);
      have_segment_velocity = true;
      previous_time = time;
    }
    return true;
  }

  rclcpp_action::GoalResponse goal_movej(
    const rclcpp_action::GoalUUID &, std::shared_ptr<const MoveJ::Goal> goal)
  {
    if (!valid_output_speed(goal->max_output_velocity) ||
      !valid_joint_goal(goal->joint_names, goal->positions, goal->max_velocity) ||
      !std::isfinite(goal->max_acceleration) || goal->max_acceleration <= 0.0 ||
      goal->max_acceleration > min_acceleration_limit(goal->joint_names) + 1e-6)
    {
      RCLCPP_WARN(
        get_logger(),
        "movej REJECTED: invalid goal (joints=%zu max_v=%.6f max_a=%.6f a_limit=%.6f)",
        goal->joint_names.size(), goal->max_velocity, goal->max_acceleration,
        min_acceleration_limit(goal->joint_names));
      return rclcpp_action::GoalResponse::REJECT;
    }
    return claim_goal("movej", goal->control_token) ? rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE :
           rclcpp_action::GoalResponse::REJECT;
  }

  rclcpp_action::GoalResponse goal_movejs(
    const rclcpp_action::GoalUUID &, std::shared_ptr<const MoveJs::Goal> goal)
  {
    if (!valid_output_speed(goal->max_output_velocity) || !valid_trajectory(goal->trajectory)) {
      RCLCPP_WARN(
        get_logger(),
        "movejs REJECTED: invalid trajectory (joints=%zu points=%zu)",
        goal->trajectory.joint_names.size(), goal->trajectory.points.size());
      return rclcpp_action::GoalResponse::REJECT;
    }
    return claim_goal("movejs", goal->control_token) ? rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE :
           rclcpp_action::GoalResponse::REJECT;
  }

  rclcpp_action::GoalResponse goal_movel(
    const rclcpp_action::GoalUUID &, std::shared_ptr<const MoveL::Goal> goal)
  {
    const auto & position = goal->target.pose.position;
    const auto & orientation = goal->target.pose.orientation;
    const double quaternion_norm =
      orientation.x * orientation.x + orientation.y * orientation.y +
      orientation.z * orientation.z + orientation.w * orientation.w;
    const char * reason = nullptr;
    if (!valid_output_speed(goal->max_output_velocity)) {
      reason = "invalid output speed limit";
    } else if (!std::isfinite(goal->max_linear_velocity) || goal->max_linear_velocity <= 0.0 ||
      goal->max_linear_velocity > linear_velocity_limit_)
    {
      reason = "invalid or out-of-range max_linear_velocity";
    } else if (!std::isfinite(goal->max_linear_acceleration) ||
      goal->max_linear_acceleration <= 0.0 ||
      goal->max_linear_acceleration > linear_acceleration_limit_)
    {
      reason = "invalid or out-of-range max_linear_acceleration";
    } else if (!std::isfinite(goal->max_angular_velocity) || goal->max_angular_velocity <= 0.0 ||
      goal->max_angular_velocity > angular_velocity_limit_)
    {
      reason = "invalid or out-of-range max_angular_velocity";
    } else if (!std::isfinite(goal->max_angular_acceleration) ||
      goal->max_angular_acceleration <= 0.0 ||
      goal->max_angular_acceleration > angular_acceleration_limit_)
    {
      reason = "invalid or out-of-range max_angular_acceleration";
    } else if (!std::isfinite(position.x) || !std::isfinite(position.y) ||
      !std::isfinite(position.z) ||
      !std::isfinite(orientation.x) || !std::isfinite(orientation.y) ||
      !std::isfinite(orientation.z) || !std::isfinite(orientation.w) ||
      std::abs(quaternion_norm - 1.0) > 1e-5)
    {
      reason = "invalid target pose / quaternion";
    }
    if (reason != nullptr) {
      RCLCPP_WARN(
        get_logger(),
        "movel REJECTED: %s target=(%.4f,%.4f,%.4f) lin_v=%.6f lin_a=%.6f "
        "ang_v=%.6f ang_a=%.6f quat_norm=%.6f limits lin_v=%.6f lin_a=%.6f ang_v=%.6f ang_a=%.6f",
        reason, position.x, position.y, position.z,
        goal->max_linear_velocity, goal->max_linear_acceleration,
        goal->max_angular_velocity, goal->max_angular_acceleration, quaternion_norm,
        linear_velocity_limit_, linear_acceleration_limit_,
        angular_velocity_limit_, angular_acceleration_limit_);
      return rclcpp_action::GoalResponse::REJECT;
    }
    return claim_goal("movel", goal->control_token) ? rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE :
           rclcpp_action::GoalResponse::REJECT;
  }

  rclcpp_action::GoalResponse goal_direct(
    const rclcpp_action::GoalUUID &, std::shared_ptr<const DirectMove::Goal> goal)
  {
    std::vector<double> targets;
    try {targets = direct_targets(*goal, hardware_snapshot());} catch (const std::exception &) {
      return rclcpp_action::GoalResponse::REJECT;
    }
    if (!valid_output_speed(goal->max_output_velocity) ||
      !valid_joint_goal(goal->joint_names, targets, goal->max_velocity)) {
      RCLCPP_WARN(
        get_logger(),
        "direct_move REJECTED: invalid goal (joints=%zu max_v=%.6f)",
        goal->joint_names.size(), goal->max_velocity);
      return rclcpp_action::GoalResponse::REJECT;
    }
    return claim_goal("direct_move", goal->control_token) ? rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE :
           rclcpp_action::GoalResponse::REJECT;
  }

  template<typename GoalHandleT>
  rclcpp_action::CancelResponse cancel_common(const std::shared_ptr<GoalHandleT>)
  {
    RCLCPP_WARN(get_logger(), "motion cancel requested");
    request_stop(MotionStopReason::ACTION_CANCEL);
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  rclcpp_action::CancelResponse cancel_movej(const std::shared_ptr<GoalHandleMoveJ> goal)
  {
    return cancel_common(goal);
  }
  rclcpp_action::CancelResponse cancel_movejs(const std::shared_ptr<GoalHandleMoveJs> goal)
  {
    return cancel_common(goal);
  }
  rclcpp_action::CancelResponse cancel_movel(const std::shared_ptr<GoalHandleMoveL> goal)
  {
    return cancel_common(goal);
  }
  rclcpp_action::CancelResponse cancel_direct(const std::shared_ptr<GoalHandleDirect> goal)
  {
    return cancel_common(goal);
  }

  template<typename ActionT, typename GoalHandleT>
  void start_action_worker(
    const std::shared_ptr<GoalHandleT> goal, const std::string & command,
    void (ManagerNode::*execute)(const std::shared_ptr<GoalHandleT>))
  {
    auto self = std::static_pointer_cast<ManagerNode>(shared_from_this());
    std::lock_guard<std::mutex> lock(worker_mutex_);
    action_workers_.erase(std::remove_if(action_workers_.begin(), action_workers_.end(),
      [](auto & worker) {return worker.wait_for(0s) == std::future_status::ready;}),
      action_workers_.end());
    action_workers_.push_back(std::async(std::launch::async,
      [self, goal, command, execute]() {
        try {
          try {
            (self.get()->*execute)(goal);
          } catch (const std::exception & error) {
            RCLCPP_ERROR(self->get_logger(), "%s exception: %s", command.c_str(), error.what());
            self->complete_action<ActionT>(goal, false, command, error.what());
          }
        } catch (const std::exception & error) {
          self->shutdown_failed_.store(true);
          RCLCPP_ERROR(self->get_logger(), "%s cleanup failed: %s", command.c_str(), error.what());
        }
      }));
    --pending_workers_;
    worker_ready_.notify_all();
  }
  void accept_movej(const std::shared_ptr<GoalHandleMoveJ> goal)
  {
    start_action_worker<MoveJ>(goal, "movej", &ManagerNode::execute_movej);
  }
  void accept_movejs(const std::shared_ptr<GoalHandleMoveJs> goal)
  {
    start_action_worker<MoveJs>(goal, "movejs", &ManagerNode::execute_movejs);
  }
  void accept_movel(const std::shared_ptr<GoalHandleMoveL> goal)
  {
    start_action_worker<MoveL>(goal, "movel", &ManagerNode::execute_movel);
  }
  void accept_direct(const std::shared_ptr<GoalHandleDirect> goal)
  {
    start_action_worker<DirectMove>(goal, "direct_move", &ManagerNode::execute_direct);
  }

  void execute_movej(const std::shared_ptr<GoalHandleMoveJ> handle)
  {
    publish_feedback<MoveJ>(handle, 0.0F, "running");
    // Dual-pipeline safety: movel switches to Pilz; pin OMPL for joint-space motion.
    move_group_->setPlanningPipelineId(kOmplPipeline);
    move_group_->setPlannerId(kOmplPlanner);
    RCLCPP_INFO(
      get_logger(), "movej using pipeline=%s planner=%s", kOmplPipeline, kOmplPlanner);
    const auto goal = handle->get_goal();
    const auto start = hardware_snapshot();
    const auto full = complete_joint_target(
      joint_limits_, start.joint_names, start.positions, goal->joint_names, goal->positions);
    std::map<std::string, double> targets;
    for (size_t i = 0; i < full.size(); ++i) {
      targets[start.joint_names[i]] = full[i];
    }
    move_group_->setMaxVelocityScalingFactor(
      clamp_scaling(goal->max_velocity / std::max(1e-9, max_joint_velocity_limit_)));
    move_group_->setMaxAccelerationScalingFactor(
      clamp_scaling(goal->max_acceleration / std::max(1e-9, max_joint_acceleration_limit_)));
    if (!move_group_->setJointValueTarget(targets)) {
      throw std::runtime_error("movej target is invalid for planning group pi_arm");
    }
    prepare_planning_start(start);
    moveit::planning_interface::MoveGroupInterface::Plan plan;
    if (plan_motion(plan) != moveit::core::MoveItErrorCode::SUCCESS) {
      throw std::runtime_error("movej planning failed");
    }
    Follow::Goal follow;
    follow.trajectory = plan.trajectory.joint_trajectory;
    complete_follow_action<MoveJ>(handle, follow, "movej");
  }

  void execute_movel(const std::shared_ptr<GoalHandleMoveL> handle)
  {
    publish_feedback<MoveL>(handle, 0.0F, "running");
    const auto goal = handle->get_goal();
    const std::string frame =
      goal->target.header.frame_id.empty() ? "base_link" : goal->target.header.frame_id;
    const auto & pose = goal->target.pose;
    RCLCPP_INFO(
      get_logger(),
      "movel start: frame=%s target xyz=(%.4f, %.4f, %.4f) quat=(%.4f, %.4f, %.4f, %.4f) "
      "req lin_v=%.6f m/s lin_a=%.6f m/s2 ang_v=%.6f rad/s ang_a=%.6f rad/s2",
      frame.c_str(), pose.position.x, pose.position.y, pose.position.z,
      pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w,
      goal->max_linear_velocity, goal->max_linear_acceleration,
      goal->max_angular_velocity, goal->max_angular_acceleration);
    RCLCPP_INFO(
      get_logger(),
      "movel angular_acc request ignored for timing; "
      "Pilz derived rot_acc=(max_trans_acc/max_trans_vel)*max_rot_vel=%.6f rad/s2 "
      "(request ang_a=%.6f rad/s2)",
      angular_acceleration_limit_, goal->max_angular_acceleration);

    const double velocity_scaling = clamp_scaling(
      std::min(
        goal->max_linear_velocity / linear_velocity_limit_,
        goal->max_angular_velocity / angular_velocity_limit_));
    const double acceleration_scaling = clamp_scaling(
      goal->max_linear_acceleration / linear_acceleration_limit_);
    RCLCPP_INFO(
      get_logger(),
      "movel scaling: vel=%.4f (effective lin=%.6f m/s ang=%.6f rad/s) "
      "acc=%.4f (effective lin_a=%.6f m/s2) limits vel=%.6f ang=%.6f acc=%.6f",
      velocity_scaling,
      velocity_scaling * linear_velocity_limit_,
      velocity_scaling * angular_velocity_limit_,
      acceleration_scaling,
      acceleration_scaling * linear_acceleration_limit_,
      linear_velocity_limit_, angular_velocity_limit_, linear_acceleration_limit_);

    move_group_->setPlanningPipelineId(kPilzPipeline);
    move_group_->setPlannerId(kPilzLinPlanner);
    move_group_->setPoseReferenceFrame(frame);
    if (!move_group_->setPoseTarget(goal->target.pose, "tool0")) {
      throw std::runtime_error("movel setPoseTarget failed for link tool0");
    }
    move_group_->setMaxVelocityScalingFactor(velocity_scaling);
    move_group_->setMaxAccelerationScalingFactor(acceleration_scaling);
    RCLCPP_INFO(
      get_logger(), "movel planning pipeline=%s planner=%s", kPilzPipeline, kPilzLinPlanner);

    moveit::planning_interface::MoveGroupInterface::Plan plan;
    prepare_planning_start(hardware_snapshot());
    const auto plan_code = plan_motion(plan);
    if (plan_code != moveit::core::MoveItErrorCode::SUCCESS) {
      RCLCPP_ERROR(
        get_logger(), "movel Pilz LIN plan failed: error_code=%d", plan_code.val);
      throw std::runtime_error(
              "movel Pilz LIN plan failed: error_code=" + std::to_string(plan_code.val));
    }

    Follow::Goal follow_goal;
    follow_goal.trajectory = plan.trajectory.joint_trajectory;
    // stamp=0 means "execute as soon as received" for joint_trajectory_controller.
    follow_goal.trajectory.header.stamp = rclcpp::Time(0, 0, get_clock()->get_clock_type());
    validate_timed_trajectory(follow_goal.trajectory);
    log_trajectory_summary("movel", follow_goal.trajectory);
    publish_feedback<MoveL>(handle, 0.3F, "sending_follow");
    // 工作线程将 Pilz 定时轨迹直接交给 JTC，复用 movejs/direct_move 的执行和收尾流程。
    complete_follow_action<MoveL>(handle, follow_goal, "movel");
  }

  void log_trajectory_summary(
    const std::string & tag, const trajectory_msgs::msg::JointTrajectory & trajectory) const
  {
    std::string joints;
    for (size_t i = 0; i < trajectory.joint_names.size(); ++i) {
      if (i > 0) {
        joints += ",";
      }
      joints += trajectory.joint_names[i];
    }
    const auto & first = trajectory.points.front();
    const auto & last = trajectory.points.back();
    const double duration = rclcpp::Duration(last.time_from_start).seconds();
    RCLCPP_INFO(
      get_logger(),
      "%s trajectory: joints=[%s] points=%zu duration=%.3fs "
      "first_t=%.3fs last_t=%.3fs first_has_vel=%d last_has_vel=%d "
      "stamp_sec=%d stamp_nanosec=%u",
      tag.c_str(), joints.c_str(), trajectory.points.size(), duration,
      rclcpp::Duration(first.time_from_start).seconds(), duration,
      first.velocities.empty() ? 0 : 1, last.velocities.empty() ? 0 : 1,
      trajectory.header.stamp.sec, trajectory.header.stamp.nanosec);
    if (!first.positions.empty() && !last.positions.empty()) {
      RCLCPP_INFO(
        get_logger(),
        "%s trajectory ends: first_q0=%.4f last_q0=%.4f delta_q0=%.4f",
        tag.c_str(), first.positions.front(), last.positions.front(),
        last.positions.front() - first.positions.front());
    }
  }

  void execute_movejs(const std::shared_ptr<GoalHandleMoveJs> handle)
  {
    publish_feedback<MoveJs>(handle, 0.0F, "running");
    Follow::Goal goal;
    goal.trajectory = handle->get_goal()->trajectory;
    complete_follow_action<MoveJs>(handle, goal, "movejs");
  }

  void execute_direct(const std::shared_ptr<GoalHandleDirect> handle)
  {
    publish_feedback<DirectMove>(handle, 0.0F, "running");
    const auto request = handle->get_goal();
    const auto targets = direct_targets(*request, hardware_snapshot());
    Follow::Goal goal;
    trajectory_msgs::msg::JointTrajectoryPoint point;
    double duration = 0.1;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (hardware_.joint_names.empty() ||
        hardware_.positions.size() != hardware_.joint_names.size())
      {
        throw std::runtime_error("hardware joint positions unavailable");
      }
      goal.trajectory.joint_names = hardware_.joint_names;
      point.positions = complete_joint_target(joint_limits_, hardware_.joint_names, hardware_.positions,
        request->joint_names, targets);
      for (size_t i = 0; i < point.positions.size(); ++i) {
        const double measured = hardware_.positions[i];
        duration = std::max(duration, std::abs(point.positions[i] - measured) / request->max_velocity);
      }
    }
    point.time_from_start = trajectory_duration(duration);
    goal.trajectory.points.push_back(point);
    complete_follow_action<DirectMove>(handle, goal, "direct_move");
  }

  template<typename ActionT, typename GoalHandleT>
  void publish_feedback(
    const std::shared_ptr<GoalHandleT> handle, float progress, const std::string & message)
  {
    auto feedback = std::make_shared<typename ActionT::Feedback>();
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      task_.progress = progress;
      feedback->task_id = task_.task_id;
    }
    feedback->progress = progress;
    feedback->message = message;
    handle->publish_feedback(feedback);
  }

  using CancelFuture = std::shared_future<rclcpp_action::Client<Follow>::CancelResponse::SharedPtr>;

  template<typename ActionT>
  auto send_tracked_goal(
    rclcpp_action::Client<ActionT> & client, const typename ActionT::Goal & goal,
    typename rclcpp_action::Client<ActionT>::SendGoalOptions options)
  {
    const auto callback = std::move(options.goal_response_callback);
    options.goal_response_callback = [this, callback](const auto & accepted) {
        try {
          if (callback) {callback(accepted);}
        } catch (const std::exception & error) {
          shutdown_failed_.store(true);
          RCLCPP_ERROR(get_logger(), "goal response cleanup failed: %s", error.what());
        }
        --pending_goal_responses_;
      };
    ++pending_goal_responses_;
    try {
      return client.async_send_goal(goal, options);
    } catch (...) {
      --pending_goal_responses_;
      throw;
    }
  }

  template<typename ActionT>
  CancelFuture cancel_goal(
    rclcpp_action::Client<ActionT> & client,
    const typename rclcpp_action::ClientGoalHandle<ActionT>::SharedPtr & goal)
  {
    // 退出时先关闭硬件写入许可，再取消规划器/JTC，避免取消期间继续下发旧目标。
    while (shutting_down_.load() && !shutdown_stop_ready_.load()) {
      std::this_thread::sleep_for(10ms);
    }
    std::lock_guard<std::mutex> lock(cancel_mutex_);
    if (cancellations_closed_) {return {};}
    if (!shutting_down_.load()) {
      cancellations_.erase(std::remove_if(cancellations_.begin(), cancellations_.end(),
        [](auto & future) {return future.wait_for(0s) == std::future_status::ready;}),
        cancellations_.end());
    }
    auto future = client.async_cancel_goal(goal);
    cancellations_.push_back(future);
    return future;
  }

  void drain_cancellations()
  {
    for (;;) {
      std::vector<CancelFuture> pending;
      {
        std::lock_guard<std::mutex> lock(cancel_mutex_);
        if (cancellations_.empty()) {cancellations_closed_ = true; return;}
        pending.swap(cancellations_);
      }
      for (auto & future : pending) {
        try {
          if (future.wait_for(std::chrono::duration<double>(operation_timeout_)) !=
            std::future_status::ready)
          {
            throw std::runtime_error("cancellation acknowledgement timed out");
          }
          const auto response = future.get();
          if (response->return_code != response->ERROR_NONE &&
            response->return_code != response->ERROR_GOAL_TERMINATED)
          {
            throw std::runtime_error("cancellation rejected: " +
              std::to_string(response->return_code));
          }
        } catch (const std::exception & error) {
          shutdown_failed_.store(true);
          RCLCPP_ERROR(get_logger(), "shutdown %s", error.what());
        }
      }
    }
  }

  moveit::core::MoveItErrorCode plan_motion(
    moveit::planning_interface::MoveGroupInterface::Plan & plan)
  {
    // Keep MoveGroupInterface's request construction/options, but avoid its
    // uninterruptible synchronous plan() wait when draining workers on exit.
    using PlanAction = moveit_msgs::action::MoveGroup;
    PlanAction::Goal goal;
    move_group_->constructMotionPlanRequest(goal.request);
    goal.planning_options.plan_only = true;
    goal.planning_options.look_around = false;
    goal.planning_options.replan = false;
    goal.planning_options.planning_scene_diff.is_diff = true;
    goal.planning_options.planning_scene_diff.robot_state.is_diff = true;
    auto & client = move_group_->getMoveGroupClient();
    auto abandoned = std::make_shared<std::atomic_bool>(false);
    rclcpp_action::Client<PlanAction>::SendGoalOptions options;
    options.goal_response_callback = [this, abandoned, &client](const auto & accepted) {
        if (accepted && abandoned->load()) {cancel_goal<PlanAction>(client, accepted);}
      };
    auto sent = send_tracked_goal<PlanAction>(client, goal, options);
    // Resolve an in-flight acceptance before leaving, so a late goal can still
    // be canceled while the context and MoveGroup client are alive.
    if (sent.wait_for(std::chrono::duration<double>(operation_timeout_)) !=
      std::future_status::ready)
    {
      abandoned->store(true);
      // The acceptance callback may have run between wait_for and abandoned.
      if (sent.wait_for(0s) == std::future_status::ready) {
        if (const auto accepted = sent.get()) {cancel_goal<PlanAction>(client, accepted);}
      }
      if (shutting_down_.load()) {shutdown_failed_.store(true);}
      return moveit::core::MoveItErrorCode::TIMED_OUT;
    }
    const auto handle = sent.get();
    if (!handle) {return moveit::core::MoveItErrorCode::FAILURE;}
    auto result = client.async_get_result(handle);
    if (wait_future_logged(result, motion_timeout_, "planning/result") !=
      std::future_status::ready)
    {
      cancel_goal<PlanAction>(client, handle);
      return moveit::core::MoveItErrorCode::PREEMPTED;
    }
    const auto wrapped = result.get();
    if (!wrapped.result) {return moveit::core::MoveItErrorCode::FAILURE;}
    plan.trajectory = wrapped.result->planned_trajectory;
    plan.start_state = wrapped.result->trajectory_start;
    plan.planning_time = wrapped.result->planning_time;
    return wrapped.result->error_code;
  }

  // Wait on an rclcpp future with periodic logs so a hang is visible in journal.
  template<typename FutureT>
  std::future_status wait_future_logged(
    FutureT & future, double timeout_sec, const std::string & stage,
    bool accepting_goal = false)
  {
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(timeout_sec));
    auto next_log = std::chrono::steady_clock::now();
    while (rclcpp::ok()) {
      const auto now = std::chrono::steady_clock::now();
      if (now >= deadline) {
        RCLCPP_ERROR(
          get_logger(), "follow wait TIMEOUT at stage=%s after %.1fs",
          stage.c_str(), timeout_sec);
        return std::future_status::timeout;
      }
      if (now >= next_log) {
        const double remain = std::chrono::duration<double>(deadline - now).count();
        RCLCPP_INFO(
          get_logger(), "follow waiting stage=%s remain=%.1fs still_frames=%d stop=%d",
          stage.c_str(), remain, still_frames_.load(), stop_requested_.load() ? 1 : 0);
        next_log = now + 1s;
      }
      const auto slice = std::min(
        std::chrono::duration<double>(0.2),
        std::chrono::duration<double>(deadline - now));
      const auto status = future.wait_for(
        std::chrono::duration_cast<std::chrono::nanoseconds>(slice));
      if (status == std::future_status::ready) {
        RCLCPP_INFO(get_logger(), "follow wait READY at stage=%s", stage.c_str());
        return status;
      }
      const bool interrupted = shutting_down_.load() ||
        (stop_requested_.load() && task_claimed_.load());
      if (interrupted && !(accepting_goal && shutting_down_.load())) {
        RCLCPP_WARN(get_logger(), "follow wait interrupted by stop at stage=%s", stage.c_str());
        return std::future_status::timeout;
      }
    }
    return std::future_status::timeout;
  }

  template<typename ActionT, typename GoalHandleT>
  void complete_follow_action(
    const std::shared_ptr<GoalHandleT> handle, Follow::Goal goal,
    const std::string & command)
  {
    const double output_speed = resolved_output_speed(handle->get_goal()->max_output_velocity);
    prepare_trajectory(goal.trajectory, output_speed, hardware_snapshot());
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      task_.joint_names = goal.trajectory.joint_names;
      task_.target_positions = goal.trajectory.points.back().positions;
      task_.arrival_state = "tracking";
    }
    // JTC 核验终点位置，manager 用连续硬件样本核验停稳。
    goal.goal_tolerance.clear();
    for (const auto & name : goal.trajectory.joint_names) {
      control_msgs::msg::JointTolerance tolerance;
      tolerance.name = name;
      tolerance.position = goal_position_tolerance_;
      tolerance.velocity = -1.0;  // JointTolerance 中 -1 清除该目标的单帧速度容差。
      goal.goal_tolerance.push_back(tolerance);
    }
    goal.goal_time_tolerance = rclcpp::Duration::from_seconds(arrival_timeout_);
    const auto lease_id = active_task_id();
    if (!set_motion_armed(true, lease_id, command + "/accepted", output_speed)) {
      if (stop_requested_.load() || handle->is_canceling()) {
        complete_action<ActionT>(handle, true, command, "stopped before arming");
        return;
      }
      throw std::runtime_error("failed to arm motion");
    }
    // 作用域守卫负责异常退出时释放租约。失败分支会再次调用 set_motion_armed，
    // 在最终请求前重新检查并发停止/故障，使清理采用最新的停止原因。
    bool completed = false;
    const auto release = [this, lease_id, &completed](int *) {
      if (!completed) {set_motion_armed(false, lease_id, "trajectory/scope_exit");}
    };
    int lease_token = 0;
    std::unique_ptr<int, decltype(release)> lease_guard(&lease_token, release);
    const double planned_duration = goal.trajectory.points.empty() ? 0.0 :
      rclcpp::Duration(goal.trajectory.points.back().time_from_start).seconds();
    const double result_timeout = trajectory_result_timeout(planned_duration, arrival_timeout_);
    bool direct_disarmed = false;
    bool stop_confirmed = true;
    const auto disarm_direct = [this, lease_id, &direct_disarmed, &stop_confirmed](const std::string & stage) {
        if (!direct_disarmed) {
          stop_confirmed = set_motion_armed(false, lease_id, stage);
          direct_disarmed = true;
        }
      };
    RCLCPP_INFO(
      get_logger(),
      "%s follow: waiting for action server '%s' (timeout=%.1fs)",
      command.c_str(), follow_action_name_.c_str(), operation_timeout_);
    if (!follow_client_->wait_for_action_server(std::chrono::duration<double>(operation_timeout_))) {
      RCLCPP_ERROR(
        get_logger(), "%s follow: action server unavailable: %s",
        command.c_str(), follow_action_name_.c_str());
      disarm_direct("direct_move/follow_server_unavailable");
      complete_action<ActionT>(handle, false, command, "trajectory controller unavailable");
      return;
    }
    RCLCPP_INFO(
      get_logger(), "%s follow: sending goal points=%zu",
      command.c_str(), goal.trajectory.points.size());
    rclcpp_action::Client<Follow>::SendGoalOptions send_options;
    send_options.goal_response_callback = [this, lease_id](const auto & accepted) {
        if (accepted && (stop_requested_.load() || !task_claimed_.load() ||
          active_task_id() != lease_id))
        {
          cancel_goal<Follow>(*follow_client_, accepted);
        }
      };
    auto send_future = send_tracked_goal<Follow>(*follow_client_, goal, send_options);
    if (wait_future_logged(send_future, operation_timeout_, command + "/send_goal", true) !=
      std::future_status::ready)
    {
      if (shutting_down_.load()) {shutdown_failed_.store(true);}
      disarm_direct("direct_move/follow_goal_timeout");
      complete_action<ActionT>(handle, false, command, "trajectory goal timeout");
      return;
    }
    auto follow_handle = send_future.get();
    if (!follow_handle) {
      RCLCPP_ERROR(get_logger(), "%s follow: goal REJECTED by controller", command.c_str());
      disarm_direct("direct_move/follow_goal_rejected");
      complete_action<ActionT>(handle, false, command, "trajectory goal rejected");
      return;
    }
    RCLCPP_INFO(
      get_logger(), "%s follow: goal ACCEPTED, waiting for result (timeout=%.1fs)",
      command.c_str(), result_timeout);
    publish_feedback<ActionT>(handle, 0.5F, "follow_executing");
    {
      std::lock_guard<std::mutex> lock(follow_mutex_);
      active_follow_goal_ = follow_handle;
    }
    // 停止关闭硬件写入后，控制器仍可能回报接受目标；在此补发取消请求。
    if (stop_requested_.load()) {cancel_goal<Follow>(*follow_client_, follow_handle);}
    // 控制器超过计划终点用掉的时间也计入本次到位预算。
    using Clock = std::chrono::steady_clock;
    const auto planned_end = Clock::now() + std::chrono::duration_cast<Clock::duration>(
      std::chrono::duration<double>(planned_duration));
    auto result_future = follow_client_->async_get_result(follow_handle);
    const auto status = wait_future_logged(
      result_future, result_timeout, command + "/get_result");
    bool backend_ok = false;
    bool arrival_timed_out = false;
    std::string detail = command;
    if (status == std::future_status::ready) {
      const auto wrapped = result_future.get();
      const int error_code = wrapped.result ? wrapped.result->error_code : -1;
      backend_ok = wrapped.result &&
        wrapped.code == rclcpp_action::ResultCode::SUCCEEDED &&
        wrapped.result->error_code == Follow::Result::SUCCESSFUL;
      detail = wrapped.result ? wrapped.result->error_string : "trajectory returned no result";
      if (wrapped.result && wrapped.result->error_code == Follow::Result::GOAL_TOLERANCE_VIOLATED) {
        arrival_timed_out = true;
        {
          std::lock_guard<std::mutex> lock(state_mutex_);
          task_.arrival_state = "not_reached";
        }
        detail = arrival_error("controller timeout");
      }
      RCLCPP_INFO(
        get_logger(),
        "%s follow: result ready ok=%d result_code=%d error_code=%d detail=%s",
        command.c_str(), backend_ok ? 1 : 0, static_cast<int>(wrapped.code),
        error_code, detail.c_str());
    } else {
      RCLCPP_ERROR(
        get_logger(), "%s follow: result TIMEOUT, canceling goal", command.c_str());
      cancel_goal<Follow>(*follow_client_, follow_handle);
      if (!stop_requested_.load() && !shutting_down_.load()) {
        arrival_timed_out = true;
        {
          std::lock_guard<std::mutex> lock(state_mutex_);
          task_.arrival_state = "not_reached";
        }
        detail = arrival_error("trajectory result timeout");
      }
    }
    {
      std::lock_guard<std::mutex> lock(follow_mutex_);
      active_follow_goal_.reset();
    }
    const auto deadline = std::min(Clock::now(), planned_end) +
      std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(arrival_timeout_));
    std::string blocker;
    bool hold_failed = false;
    if (backend_ok && !stop_requested_.load() && !wait_arrival(deadline, blocker, hold_failed)) {
      backend_ok = false;
      arrival_timed_out = !hold_failed;
      detail = hold_failed ? "failed to retain position hold: " + blocker :
        arrival_error("settling") + "; " + blocker;
    }
    // 到位超时仍返回失败。当前位置保持接管轨迹后，旧租约的清理不能再释放保持。
    bool held_after_timeout = false;
    if (arrival_timed_out && !stop_requested_.load() && !handle->is_canceling()) {
      std::string hold_detail;
      held_after_timeout = set_motion_armed(false, 0U, "arrival/current_position_hold", 0.0, true, &hold_detail);
      if (!held_after_timeout) {detail += "; hold unconfirmed: " + hold_detail;}
    }
    if ((!backend_ok && !held_after_timeout && !hold_failed) ||
      stop_requested_.load() || handle->is_canceling())
    {
      disarm_direct("direct_move/follow_result");
    }
    if (!stop_confirmed) {backend_ok = false; detail += "; motor stop unconfirmed";}
    completed = complete_action<ActionT>(handle, backend_ok, command, detail,
      hold_failed ? 3003 : 3001) || held_after_timeout;
  }

  template<typename GoalHandleT, typename ResultT>
  bool abort_failed_action(
    const std::shared_ptr<GoalHandleT> & handle, const std::shared_ptr<ResultT> & result)
  {
    // 先更新 TaskState，再回复 action；返回 false 让外层租约守卫继续负责硬件清理。
    finish_task(pi_arm_interfaces::msg::TaskState::FAILED, result->code, result->message);
    handle->abort(result);
    return false;
  }

  template<typename ActionT, typename GoalHandleT>
  bool complete_action(
    const std::shared_ptr<GoalHandleT> handle, bool backend_ok,
    const std::string & command, const std::string & detail = "", int failure_code = 3001)
  {
    RCLCPP_INFO(
      get_logger(),
      "%s complete_action: backend_ok=%d detail=%s stop=%d canceling=%d still_frames=%d",
      command.c_str(), backend_ok ? 1 : 0, detail.c_str(),
      stop_requested_.load() ? 1 : 0, handle->is_canceling() ? 1 : 0, still_frames_.load());
    auto result = std::make_shared<typename ActionT::Result>();
    if (handle->is_canceling() || stop_requested_.load()) {
      auto reason = stop_reason_.load();
      if (reason == MotionStopReason::NONE) {
        reason = handle->is_canceling() ? MotionStopReason::ACTION_CANCEL :
          MotionStopReason::STOP_SERVICE;
      }
      // Await/establish hold even when the action result wins the race with
      // the service callback. Repeated holds are idempotent in the backend.
      std::string hold_detail;
      auto outcome = motion_stop_outcome(reason);
      if (holds_position_on_stop(reason) &&
        !set_motion_armed(false, 0U, "canceled/current_position_hold", 0.0, true, &hold_detail))
      {
        outcome = {false, 3006, pi_arm_interfaces::msg::TaskState::FAILED,
          hold_detail.c_str()};
      }
      result->success = outcome.success;
      result->code = outcome.code;
      result->message = outcome.message;
      if (reason == MotionStopReason::COMMAND_REJECTED) {
        std::lock_guard<std::mutex> lock(state_mutex_);
        result->message = task_.message;
        if (outcome.code == 3006) {result->message += "；" + hold_detail;}
      }
      finish_task(outcome.task_status, outcome.code, result->message);
      RCLCPP_WARN(
        get_logger(), "%s terminated by %s: code=%d message=%s",
        command.c_str(), motion_stop_reason_name(reason), result->code, result->message.c_str());
      if (reason == MotionStopReason::ACTION_CANCEL && handle->is_canceling()) {
        handle->canceled(result);
      } else {
        handle->abort(result);
      }
      return false;
    }
    if (!backend_ok) {
      result->success = false;
      result->code = failure_code;
      result->message = detail.empty() ? command + " backend failed" : detail;
      RCLCPP_ERROR(
        get_logger(), "%s aborted: code=%d message=%s",
        command.c_str(), result->code, result->message.c_str());
      return abort_failed_action(handle, result);
    }
    std::unique_lock<std::mutex> command_lock(command_mutex_);
    if (stop_requested_.load() || handle->is_canceling()) {
      command_lock.unlock();
      return complete_action<ActionT>(handle, true, command, "motion stopped");
    }
    RCLCPP_INFO(get_logger(), "%s succeeded; holding position", command.c_str());
    result->success = true;
    result->code = 0;
    result->message = "ok";
    publish_feedback<ActionT>(handle, 1.0F, "completed");
    finish_task(pi_arm_interfaces::msg::TaskState::SUCCEEDED, 0, "ok");
    command_lock.unlock();
    handle->succeed(result);
    return true;
  }

  void record_stop_reason(const MotionStopReason reason)
  {
    auto current = stop_reason_.load();
    while (motion_stop_priority(reason) > motion_stop_priority(current) &&
      !stop_reason_.compare_exchange_weak(current, reason))
    {
      // compare_exchange updates current; retry only while the new reason has
      // greater diagnostic priority than the reason recorded by another thread.
    }
  }

  bool request_stop(
    const MotionStopReason reason, const std::string & expected_token = "", std::string * detail = nullptr,
    std::uint64_t expected_task = 0U)
  {
    // Block new claims until the hardware stop/hold and cancellation finish.
    std::lock_guard<std::mutex> command_lock(command_mutex_);
    if (!expected_token.empty() && expected_token != control_token_) {return true;}
    if (expected_task && (!task_claimed_.load() || active_task_id() != expected_task)) {return true;}
    control_token_.clear();
    {
      std::lock_guard<std::mutex> state_lock(state_mutex_);
      position_hold_.reset();
      hold_in_session_ = false;
    }
    if (shutting_down_.load() && reason != MotionStopReason::NODE_SHUTDOWN) {
      if (detail) {*detail = "controller is shutting down";}
      record_stop_reason(reason);
      return false;
    }
    if (!task_claimed_.load()) {stop_reason_.store(MotionStopReason::NONE);}
    record_stop_reason(reason);
    const bool already_stopping = stop_requested_.exchange(true);
    const bool hold = holds_position_on_stop(stop_reason_.load());
    bool stopped = set_motion_armed(false, 0U, "stop_or_cancel", 0.0, hold, detail,
      std::chrono::steady_clock::time_point::max(), reason == MotionStopReason::STOP_SERVICE);
    if (stopped && reason == MotionStopReason::STOP_SERVICE && !hold) {
      if (detail) {*detail = "fault stop acknowledged; position hold NOT confirmed";}
      stopped = false;
    }
    if (reason == MotionStopReason::NODE_SHUTDOWN) {shutdown_stop_ready_.store(true);}
    // A later hardware fault must override an earlier successful user hold.
    if (already_stopping && task_claimed_.load()) {return stopped;}
    if (move_group_) {
      move_group_->stop();
    }
    rclcpp_action::ClientGoalHandle<Follow>::SharedPtr follow_goal;
    {
      std::lock_guard<std::mutex> lock(follow_mutex_);
      follow_goal = active_follow_goal_;
    }
    if (follow_goal) {
      auto cancel_future = cancel_goal<Follow>(*follow_client_, follow_goal);
      if (cancel_future.wait_for(std::chrono::duration<double>(operation_timeout_)) !=
        std::future_status::ready)
      {
        RCLCPP_WARN(get_logger(), "Timed out waiting for trajectory cancellation");
      }
    }
    return stopped;
  }

  void stop_callback(
    const std::shared_ptr<pi_arm_interfaces::srv::StopMotion::Request>,
    std::shared_ptr<pi_arm_interfaces::srv::StopMotion::Response> response)
  {
    response->success = request_stop(MotionStopReason::STOP_SERVICE, "", &response->message);
    response->code = response->success ? 0 : 2002;
  }

  double hardware_timeout_;
  double control_lease_timeout_;
  std::string controller_instance_id_;
  std::string control_token_;
  std::uint64_t control_generation_{0};
  std::chrono::steady_clock::time_point control_deadline_{};
  rclcpp::CallbackGroup::SharedPtr control_group_;
  rclcpp::CallbackGroup::SharedPtr motor_reply_group_;
  rclcpp::executors::SingleThreadedExecutor motor_reply_executor_;
  rclcpp::Service<pi_arm_interfaces::srv::ControlSession>::SharedPtr control_service_;
  rclcpp::TimerBase::SharedPtr control_timer_;
  double operation_timeout_;
  double motion_timeout_;
  double still_velocity_;
  double goal_position_tolerance_;
  double arrival_stable_time_;
  double arrival_span_;
  double arrival_drift_;
  double arrival_timeout_;
  std::optional<ArrivalWindow> arrival_window_;
  std::optional<SessionHold> position_hold_;
  std::vector<WindowFailure> window_failures_;
  bool hold_in_session_{false};
  std::map<std::string, JointLimits> joint_limits_;
  std::unique_ptr<pi_arm_transmission::CableKinematics> cable_;
  std::string cable_model_name_;
  std::unique_ptr<const pi_arm_transmission::J2Prediction> j2_;
  std::vector<std::string> feedback_order_;
  std::vector<int32_t> motor_order_;
  pi_arm_transmission::Vector6 protocol_ratios_{};
  double max_joint_velocity_limit_{0.0};
  double max_joint_acceleration_limit_{0.0};
  double linear_velocity_limit_;
  double linear_acceleration_limit_;
  double angular_velocity_limit_;
  double angular_acceleration_limit_;
  double state_rate_;
  std::string follow_action_name_;

  std::mutex state_mutex_;
  std::mutex follow_mutex_;
  std::mutex command_mutex_;
  std::mutex motion_gate_mutex_;
  std::optional<std::pair<std::uint64_t, std::string>> failed_hold_;
  std::atomic_uint64_t capture_task_id_{0};
  std::mutex worker_mutex_;
  std::condition_variable worker_ready_;
  size_t pending_workers_{0};
  std::vector<std::future<void>> action_workers_;
  std::mutex cancel_mutex_;
  std::vector<CancelFuture> cancellations_;
  std::atomic_size_t pending_goal_responses_{0};
  bool cancellations_closed_{false};
  std::atomic_bool shutting_down_{false};
  std::atomic_bool shutdown_stop_ready_{false};
  std::atomic_bool shutdown_failed_{false};
  std::atomic_bool preview_active_{false};
  rclcpp::Service<pi_arm_interfaces::srv::PreviewMotion>::SharedPtr preview_service_;
  rclcpp::Client<moveit_msgs::srv::GetPositionIK>::SharedPtr ik_client_;
  pi_arm_interfaces::msg::HardwareState hardware_;
  pi_arm_interfaces::msg::TaskState task_;
  rclcpp::Time last_hardware_time_{0, 0, RCL_ROS_TIME};
  std::atomic_bool task_claimed_{false};
  std::atomic_bool stop_requested_{false};
  std::atomic<MotionStopReason> stop_reason_{MotionStopReason::NONE};
  std::atomic_uint64_t next_task_id_{1};
  std::atomic_int still_frames_{0};
  std::atomic_int raw_still_frames_{0};

  std::unique_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
  rclcpp_action::Client<Follow>::SharedPtr follow_client_;
  rclcpp_action::ClientGoalHandle<Follow>::SharedPtr active_follow_goal_;
  rclcpp::Subscription<pi_arm_interfaces::msg::HardwareState>::SharedPtr hardware_sub_;
  rclcpp::Publisher<pi_arm_interfaces::msg::RobotState>::SharedPtr state_pub_;
  rclcpp::TimerBase::SharedPtr state_timer_;
  rclcpp::Client<pi_arm_interfaces::srv::ManageMotor>::SharedPtr enable_client_;
  rclcpp::Client<pi_arm_interfaces::srv::SetTeaching>::SharedPtr teaching_client_;
  rclcpp::Service<pi_arm_interfaces::srv::SetTeaching>::SharedPtr teaching_service_;
  rclcpp::Client<pi_arm_interfaces::srv::ManageMotor>::SharedPtr disable_client_;
  rclcpp::Client<pi_arm_interfaces::srv::ManageMotor>::SharedPtr reset_client_;
  rclcpp::Client<pi_arm_interfaces::srv::SetMotionArmed>::SharedPtr motion_arm_client_;

  rclcpp::Service<pi_arm_interfaces::srv::ManageMotor>::SharedPtr enable_service_;
  rclcpp::Service<pi_arm_interfaces::srv::ManageMotor>::SharedPtr disable_service_;
  rclcpp::Service<pi_arm_interfaces::srv::ManageMotor>::SharedPtr reset_service_;
  rclcpp::Client<pi_arm_interfaces::srv::ManageMotor>::SharedPtr reboot_client_;
  rclcpp::Service<pi_arm_interfaces::srv::ManageMotor>::SharedPtr reboot_service_;

  rclcpp::Service<pi_arm_interfaces::srv::StopMotion>::SharedPtr stop_service_;
  rclcpp::CallbackGroup::SharedPtr service_group_;
  rclcpp::CallbackGroup::SharedPtr action_group_;
  rclcpp_action::Server<MoveJ>::SharedPtr movej_server_;
  rclcpp_action::Server<MoveJs>::SharedPtr movejs_server_;
  rclcpp_action::Server<MoveL>::SharedPtr movel_server_;
  rclcpp_action::Server<DirectMove>::SharedPtr direct_server_;
};

}  // namespace pi_arm_manager

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<pi_arm_manager::ManagerNode>();
  try {
    node->initialize();
  } catch (const std::exception & error) {
    RCLCPP_FATAL(node->get_logger(), "Manager initialization failed: %s", error.what());
    node->release_resources();
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::executors::MultiThreadedExecutor executor(
    rclcpp::ExecutorOptions(), std::max(4U, std::thread::hardware_concurrency()));
  executor.add_node(node);
  const auto context = node->get_node_base_interface()->get_context();
  const auto shutdown_callback = context->add_pre_shutdown_callback(
    [weak_node = std::weak_ptr<pi_arm_manager::ManagerNode>(node)] {
      if (const auto manager = weak_node.lock()) {manager->prepare_shutdown();}
    });
  executor.spin();
  rclcpp::shutdown();
  context->remove_pre_shutdown_callback(shutdown_callback);
  const bool confirmed = node->shutdown_confirmed();
  executor.remove_node(node);
  node->release_resources();
  node.reset();
  return confirmed ? 0 : 1;
}
