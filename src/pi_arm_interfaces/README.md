# pi_arm_interfaces

ROS 2 公共接口定义包。硬件、manager、任务包和网关通过这里的消息、服务和动作交换数据，rosidl 为它们生成 C++/Python 类型。除显式命名为 `deg` 的调试字段，ROS 运动数据使用 SI 单位：rad、rad/s、m、s。

## 消息

| 定义 | 内容及常用 Topic |
| --- | --- |
| [JointEffort](msg/JointEffort.msg) | `/joint_effort_controller/commands` 上的 J1～J6 关节力矩流，含 ROS 时间戳、会话号、递增序号和六维 N·m 目标 |
| [HardwareState](msg/HardwareState.msg) | 六轴反馈、原始协议/输出角、标定、诊断、写入许可及示教/停止状态；`/pi_arm/hardware_state` |
| [RobotState](msg/RobotState.msg) | manager 聚合整机状态、硬件和任务；`/pi_arm/state` |
| [TaskState](msg/TaskState.msg) | task_id、进度、结果、到位阶段、目标/误差；IDLE=0、RUNNING=1、SUCCEEDED=2、CANCELED=3、FAILED=4 |
| [ExecutionState](msg/ExecutionState.msg) | 程序/会话、步骤、暂停停止、控制器实例与停止确认；`/pi_arm/execution/state` |

## 动作

| 定义 | 正常 manager 入口 | 语义 |
| --- | --- | --- |
| [DirectMove](action/DirectMove.action) | `/pi_arm/direct_move` | 关节目标或 `output_space` 输出轴目标，受限位和限速约束的插值 |
| [MoveJ](action/MoveJ.action) | `/pi_arm/movej` | 六轴关节目标经 MoveIt 规划 |
| [MoveJs](action/MoveJs.action) | `/pi_arm/movejs` | 带时间的六关节轨迹 |
| [MoveL](action/MoveL.action) | `/pi_arm/movel` | base_link 下 tool0 目标，Pilz LIN |

调用动作后，从反馈取得任务号，通过终态和到位核验结果判断完成情况。`max_output_velocity=0` 选择默认 20°/s，非零使用 rad/s。关节顺序见 [源码索引](../README.md)。

四种运动 Goal 均有 `control_token`。持有控制会话时须使用匹配的令牌；没有控制会话时可留空。manager 对每个 Goal 检查令牌和有效期。任务编号应与 RobotState 的 `controller_instance_id` 一起核对，避免重启后混淆任务。

## 服务

| 定义 | 服务入口 | 作用 |
| --- | --- | --- |
| [ManageMotor](srv/ManageMotor.srv) | `/pi_arm/enable_motor`、`/pi_arm/disable_motor`、`/pi_arm/reset_motor`、`/pi_arm/reboot_motor` | 使能、关闭、清错或重启；ID 0 表示全部，重启选择单个 ID 1–6 |
| [SetMotionArmed](srv/SetMotionArmed.srv) | `/pi_arm/hardware/set_motion_armed`，供控制链内部使用 | 申请或释放运动写入租约、设置输出轴限速；释放时，非零 lease 的 hold 保留到位目标，零 lease 的 hold 停止并保持当前位置 |
| [SetTeaching](srv/SetTeaching.srv) | `/pi_arm/set_teaching` | 进入拖拽示教或退出并保持当前位置 |
| [StopMotion](srv/StopMotion.srv) | `/pi_arm/stop_motion` | 取消当前运动并保持当前位置，返回保持确认结果或失败原因 |
| [TorqueControl](srv/TorqueControl.srv) | `/pi_arm/hardware/torque`，管理[力矩会话](../pi_arm_hardware/README.md#关节力矩控制)。`/pi_arm/commissioning/torque` 仅支持单电机 |
| [AxisTest](srv/AxisTest.srv) | `/pi_arm/commissioning/axis_test` | 维护模式的 start/heartbeat/stop，步进与速度单位为 °、°/s |
| [SetZeroReference](srv/SetZeroReference.srv) | `/pi_arm/tasks/set_zero_reference` | 确认实物参考姿态并采集软件零点，参考关节角使用 rad；转调 `/pi_arm/commissioning/set_zero_reference`，调用方式见 [任务包](../pi_arm_tasks/README.md) |
| [PreviewMotion](srv/PreviewMotion.srv) | `/pi_arm/preview_motion` | 根据 joint/output/ik/lin 请求计算目标和轨迹，供前端预览 |
| [ControlSession](srv/ControlSession.srv) | `/pi_arm/control_session` | acquire/renew/release 独占控制权；默认 500 ms 续租，3 s 过期 |
| [ExecutionCommand](srv/ExecutionCommand.srv) | `/pi_arm/execution/command` | 程序、SDK 会话、有限步进与历史查询；命令和 JSON 参数见 [执行服务](../../docs/execution.md) |

`SetMotionArmed` 的租约是一次运动的临时写入许可，用 `lease_id` 关联任务与清理请求。正常到位释放该许可时保留最终目标；用户停止使用零 lease 捕获当前位置。该服务由控制链内部协调，上层程序通过动作或 `StopMotion` 发起操作。

Python 程序从 `pi_arm_interfaces.msg`、`pi_arm_interfaces.srv` 和 `pi_arm_interfaces.action` 导入生成的类型，用 `rclpy` 创建订阅、服务客户端或 `ActionClient`。调用顺序及字段用法可参考 [ros_bridge.py](../pi_arm_websocket/pi_arm_websocket/ros_bridge.py)。正常模式的上述管理入口由 manager 提供；维护模式的电机管理服务使用 `/pi_arm/commissioning/` 前缀。

修改字段时同步硬件发布、manager、网关与消费者测试。此包的验证以接口生成及各消费者测试为主；可用 `ros2 interface show pi_arm_interfaces/msg/RobotState` 检查安装结果。
