# pi_arm_hardware

ros2_control 的 `SystemInterface` 插件包，通过六轴 Backend 将关节命令映射到电机输出轴/CAN，并将编码器反馈反解为关节状态。正常控制、只读监测和 commissioning 共用这里的模型与诊断逻辑。

## 模块

| 文件 | 职责 |
| --- | --- |
| [pi_arm_system.cpp](src/pi_arm_system.cpp) | 插件生命周期、position/velocity/effort 接口、硬件状态发布和管理服务 |
| [joint_effort_controller.cpp](src/joint_effort_controller.cpp) | 接收六维目标，在控制周期内写入关节 effort 接口和会话信息 |
| [torque.cpp](src/torque.cpp) | 力矩会话、按反馈换算六轴电流、续期与整组停止 |
| [backend.cpp](src/backend.cpp) | RealBackend、实机反馈有效性、租约、停止确认、保持与拖拽示教 |
| [mock_backend.cpp](src/mock_backend.cpp) | MockBackend，提供确定性的命令反馈和模拟管理操作 |
| [backend_common.hpp](src/backend_common.hpp) | 两种后端共用的配置校验、速度限幅和关节与电机依赖关系 |
| [actuator_coordinates.cpp](src/actuator_coordinates.cpp) | 协议度、减速比、安装方向与输出轴弧度转换 |
| [calibration.cpp](src/calibration.cpp) | 加载接受的参考、核验配置指纹、计算软件零偏 |
| [software_zero.cpp](src/software_zero.cpp)、[zero_reference.cpp](src/zero_reference.cpp) | 静止采样、计算整组六轴零偏，并保存和加载软件参考 |
| [axis_test.cpp](src/axis_test.cpp) | 独立电机/关节方向测试及心跳、行程、编码后路径检查 |
| [monitor_node.cpp](src/monitor_node.cpp) | `pi_arm_hardware_monitor_node`，只读或 commissioning 入口 |
| [hardware_state_message.cpp](src/hardware_state_message.cpp) | 正常控制、只读和 commissioning 共用的硬件状态消息转换 |
| [motion_write_gate.hpp](include/pi_arm_hardware/motion_write_gate.hpp) | 新控制器命令与当前运动租约匹配，隔离旧目标 |
| [motion_detector.hpp](include/pi_arm_hardware/motion_detector.hpp) | 基于新鲜编码器角度和持续速度的反馈运动判定、防抖与稳定期 |

配置、R10 参考与零点流程见 [config/README.md](config/README.md)。插件描述为 [pi_arm_hardware_plugin.xml](pi_arm_hardware_plugin.xml)，由 [bringup](../pi_arm_bringup/README.md) 加载。位置控制器通过 position/velocity 接口提交目标。力矩控制器通过 effort 接口提交目标。后端转换后发送给 CAN 驱动，反馈沿相反方向换算并发布。

## 关节力矩控制

普通可写 CAN 后端加载 `joint_trajectory_controller` 和 `joint_effort_controller`。两个控制器可同时处于 active，分别占用位置与速度接口、力矩接口。底层每次仅允许一种输出。只读监测不提供力矩服务，维护模式保留单电机预紧和独立的位置方向测试。

1. 普通模式要求六轴静止、使能、反馈有效、已完成标定且位置任务已结束。向 `/pi_arm/hardware/torque` 发送 [TorqueControl](../pi_arm_interfaces/srv/TorqueControl.srv)，填写 `operation=start` 和非空 `owner`，`motor_id=0`、`torque_nm=0`。成功响应分配 `session_id`，等第一帧目标才开始输出。
2. 向 `/joint_effort_controller/commands` 发布 [JointEffort](../pi_arm_interfaces/msg/JointEffort.msg)。填入 ROS 当前时间、会话号、从 1 开始严格递增的序号和按 J1～J6 排列的六个 N·m 值。J3、J4、J5 按复合关节总角定义。发布端可逐帧改变目标，建议每 20～100 ms 一帧。QoS 为可靠、深度 1。发送端和控制器需要同步时钟。
3. 订阅回调只更新实时缓冲区。控制器忽略激活前、未来和超过 150 ms 的样本。硬件层拒绝旧会话和重复或倒退的序号。树莓派每个控制周期（默认 20 ms，实验档 10 ms）从 `read()` 取得编码器姿态和传动速度逆映射 `B = ∂q/∂θ输出轴`，在 `write()` 按虚功关系计算 `τ输出轴 = Bᵀ τ关节`，再按安装方向、电机常数、减速比及电流分辨率换算。CAN 驱动按组更新六路 0xA1 帧，帧在总线上依次发送。
4. `/pi_arm/hardware_state` 的 `torque_sequence` 记录已接收的最新序号，`torque_cycles` 记录已提交的本地输出周期数。查看 `torque_streaming`、`torque_targets_raw`、`motor_iq_raw`、`torque_status` 和停止确认状态。电流估算无法直接测得实际绳张力，当前接口不自动补偿重力。
5. 结束时向同一服务发送 `operation=stop` 和当前会话号。没有新目标达 400 ms、普通控制循环中断超过 120 ms、控制器停用、目标全零或整组低于分辨率、非有限目标、超峰值、应答丢失等情况均触发停止。输出轴单次行程限 5°，连续操作相对起点限 30°，速度限 20°/s。超过额定力矩时本次输出总时长限 1 s。整组 0x81 撤力后需重新发起位置任务，负载需外部支撑。

单电机请求使用同一服务，`motor_id` 为 1～6，`torque_nm` 为有符号的减速器输出轴力矩。用相同 `owner`、`session_id` 和 `operation=heartbeat` 确认并续期。维护模式使用 `/pi_arm/commissioning/torque`。接入示例与故障回归见[虚拟 CAN 验证](../../scripts/README.md#普通模式六轴力矩回归)。

## 关键行为

- 正常运动要求反馈完整新鲜、标定有效且取得控制许可。缺少反馈或标定无效时仍发布已有原始数据和诊断原因。位置校验包括输出轴范围和反解后的关节限位。
- J2/J3 的反馈与起点容差为 3°；下发目标坚持标准限位。起点落在容差带时，生成命令会投影到最近标准边界。
- A4 是带速度上限的位置命令，速度字段按协议度/秒向下取整。普通运动的时序由控制器采样位置决定，速度字段用于约束电机跟随速度。
- A4 的位置分辨率为 0.01 协议度。驱动核验六个实际编码值对应的关节角和输出轴角。靠近端点时选择范围内的邻近刻度，找不到可用组合时拒绝本次运动，并保留反馈和停止入口。
- 成功到位后保留最后 A4 位置目标。正常取消/网页停止关闭轨迹写入、清空旧指令，再用新鲜协议角下发 A4 保持。故障、超时、下使能、进入示教和服务退出按各自的停止策略处理。
- 进入示教通过 0x81 释放位置闭环；退出时捕获新鲜、静止的协议角，以 1°/s 输出轴上限建立当前位置保持，并确认 A4 回包和反馈。
- 0x07 重启后核验反馈恢复及电机关闭状态。输出轴参考跳变超过 0.2° 或无法核验时，记录 `REBOOT_REFERENCE_UNVERIFIED` 并要求人工核对姿态和参考。该故障标志保存在当前进程内。
- commissioning 的电机测试用于观察协议方向，关节测试用于检查绳索映射及耦合电机运动；两者按各自的行程和输出范围执行。

`/pi_arm/hardware_state` 发布反馈与诊断；`/pi_arm/hardware/*` 管理服务供 manager 调用。只读模式发布监测数据，commissioning 通过 `/pi_arm/commissioning/*` 提供维护服务。

生命周期分为“停用后等待再次激活”和“退出并释放资源”两种情况：

| 阶段 | 处理顺序与结果 |
| --- | --- |
| 停用（deactivate） | 撤销运动许可，保留 CAN 反馈读取，等待再次激活 |
| 再次激活（activate） | 恢复租约申请、位置保持和示教服务，后续运动申请新租约 |
| cleanup / shutdown / error | 先结束服务线程，再停止运动，随后关闭 CAN 线程和 socket，最后释放接口独占锁 |

插件的激活、停用与管理服务串行处理。停止应答缺失时，日志记录 `STOP UNCONFIRMED`，供操作者检查通信和停止结果。

## 停止并保持

内部 `SetMotionArmed(armed=false, hold_position=true, lease_id=0)` 表示取消轨迹并保持当前编码器位置；非零 lease 的 hold 表示正常到位后保留最终目标。停止目标直接取自原始协议位置，角度/速度反馈的有效期为 100 ms，状态反馈沿用新鲜度配置。保持请求作用于已使能电机。等待 CAN 应答时，状态发布继续使用控制循环最新一次采样的时间戳。

保持目标的输出轴速度上限为 1°/s，用于修正采样及通信期间的微小位置差。驱动确认 A4 应答、新角度/状态、静止和位置误差后返回成功。重复停止保留同一目标；新的运动任务取得新租约后接管位置目标。

保持未确认时返回 `HOLD UNCONFIRMED`，设置 `motion_stop_failed` 并禁止新运动。正常控制时，如果全部目标电机已应答 A4、连接和反馈正常，但 1 秒内未能确认静止或位置误差合格，保留固定 A4 目标。单帧恢复无法清除失败状态。缺少应答、断线、电机报错等故障仍走故障停止，0x81 会释放位置闭环。应先确认人员安全和可靠支撑，再排查并处理故障。

全部电机已下使能或处于拖拽示教时，停止请求保持原有释放状态。commissioning 的操作员停止和心跳超时会保持正在测试的电机；异常与退出使用故障停止，自动到达终点则执行测试结束流程。

## 反馈运动状态

实机的 `motor_moving` / `moving` 由各输出轴、各关节独立的 `MotionDetector` 判定，正常控制和 monitor 共用。原始协议角、关节位置和速度按实际计算值发布，运动标志单独进行时间防抖；mock 使用理想命令反馈。

- 速度阈值取 URDF `moving_speed_threshold_rad_s`，默认 0.01°/s。超过阈值的同方向速度持续 150 ms 后形成运动证据。
- 检查最近 500 ms 的角度跨度，去掉一个最高和一个最低采样。输出轴允许 0.02° 的峰峰波动。关节侧按当前绳索逆雅可比折算，计入耦合和腕部交换。
- 窗口内的位移超过两刻度折算量和速度阈值乘以窗口时长时，检查是否超出波动范围或存在持续漂移。即使协议速度为零，拟合速度超过阈值且 R² ≥ 0.90 也按持续漂移处理。位置证据需持续 40 ms。
- 位置运动标志清除后，还需满足 300 ms 停稳条件。停稳计时与位置窗口并行，持续速度或漂移会重新计时。
- 每次新 CAN 回包推进一次检测。缺失/非有限反馈、时间倒退或超过 250 ms 的采样间断会重建检测器，并重新积累稳定反馈。使用运动标志时同时检查 `fresh`、连接、标定和运动学状态。

manager 在已到位任务之后持续检查实际位置、速度和关节运动标志。窗口有效时，电机运动标志单独置位不会阻止下一步。关节标志由[到位与保持窗口](../pi_arm_manager/README.md#到位与保持)逐轴核验小幅往返。首次启动和失去有效记录后仍检查原始运动标志。

## 验证

`test/test_system_configuration.cpp` 覆盖插件配置入口；`test/test_backend.cpp`、`test/test_motion_write_gate.cpp` 覆盖后端与租约；`test/test_motion_detector.cpp` 覆盖静止噪声、低速、持续速度、稳定期与缓存/失效反馈。`test/vcan_backend_probe.cpp`、`test/vcan_reboot_probe.cpp`、`test/vcan_motion_probe.cpp` 由 [vcan 脚本](../../scripts/README.md) 编译/调用，在虚拟 CAN 上验证生产 RealBackend。

[test_backend_lifecycle_vcan.py](../../scripts/test_backend_lifecycle_vcan.py) 验证停用后的租约门禁、重新激活、插件 shutdown/error/cleanup、停止应答缺失及重复清理。启用 `BUILD_TESTING` 构建后，使用空闲的虚拟 `vcan0` 和 ROS 域 100 运行：`ROS_DOMAIN_ID=100 python3 scripts/test_backend_lifecycle_vcan.py --probe build/pi_arm_hardware/vcan_lifecycle_probe --log-dir /tmp/backend-lifecycle`。探针在生命周期回调后保留插件对象，检查 CAN socket 与独占锁是否已释放。
