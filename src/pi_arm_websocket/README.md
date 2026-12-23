# pi_arm_websocket

Python WebSocket ↔ ROS 2 网关，负责网页命令、状态推送、持久化点位和模型坐标显示。位置运动请求转给 manager，关节力矩进入 ros2_control 控制器，维护请求转给维护节点或任务服务。坐标显示通过 URDF 正运动学（FK）计算；HTML 静态服务由根目录启动脚本另行启动。

## 文件与节点

| 模块 | 职责 |
| --- | --- |
| [gateway.py](pi_arm_websocket/gateway.py) | 进程入口、WebSocket 连接管理和状态推送 |
| [state_payload.py](pi_arm_websocket/state_payload.py) | 将同一状态快照转换为协议字段，处理单位、无反馈默认值和非有限数值 |
| [ros_bridge.py](pi_arm_websocket/ros_bridge.py) | `pi_arm_websocket` 节点、ROS 客户端、反馈快照与动作生命周期 |
| [commands.py](pi_arm_websocket/commands.py) | 命令参数/模式校验、单位转换、服务和动作分发 |
| [rotations.py](pi_arm_websocket/rotations.py) | 命令与反馈共享的角度单位、RPY/四元数换算 |
| [protocol.py](pi_arm_websocket/protocol.py) | JSON 校验、错误码、字段精度及合法命令 |
| [points.py](pi_arm_websocket/points.py) | 点位库、版本冲突校验、文件锁/fsync/原子替换 |
| [frames.py](pi_arm_websocket/frames.py) | 同帧六关节的 URDF FK，包含 mimic、各关节坐标系与 tool0 |
| [presets.py](pi_arm_websocket/presets.py) | 定义机械零位（打包姿态）的关节角，提供打包和零位运动目标及其可用状态 |
| [motion_limits.py](pi_arm_websocket/motion_limits.py) | 关节速度和输出轴限速默认 20°/s，直接请求 MoveL 时姿态角速度默认 10°/s，直线速度上限为 200 mm/s |
| [websocket.launch.py](launch/websocket.launch.py) | 独立网关入口；整体运行通常用 bringup |

默认 host `0.0.0.0`、port `8765`、推送周期 `100 ms`、状态超时 `1 s`、请求超时 `5 s`。其他参数包括 `hardware_type`、`read_only`、`commissioning`、`calibration_file`、`points_file`、`frame_model_file`、`joint_names`。

普通模式订阅 `/pi_arm/state` 并使用 manager；只读/commissioning 订阅 `/pi_arm/hardware_state`。只读模式保留状态和点位功能；commissioning 创建维护管理、AxisTest、单电机力矩及软件标零任务的服务客户端，使用独立维护链路。

## 协议

请求格式：`{"type":"req","msg_id":1,"cmd":"point_list","params":{}}`。
响应：`type=rsp`，通过 `msg_id` 对应请求。`code=0` 表示请求成功，`ms` 保存文字说明，`data` 保存结果数据。状态为 `type=state`，包含任务、硬件许可、坐标与能力字段，前端按能力开放功能。

编写客户端时，连接 `ws://树莓派IP:8765`，发送上面的 JSON 即可读取点位库；成功响应的 `data` 包含 `revision` 和 `points`。连接中会持续收到状态推送，因此按 `type` 区分状态与请求响应，再用 `msg_id` 对应已发送的请求。连续请求使用不同的 `msg_id`，网关返回的 `ms` 可直接显示给操作者。

| 命令 | 路由/语义 |
| --- | --- |
| `motor_move` / `move` | 单关节 / 完整六关节目标，经 DirectMove 执行 |
| `output_move` | 六个模型输出轴角，经绳索反解和 DirectMove |
| `move_preset` | 打包 / 零位，前端可设置关节速度，仍受输出轴限速约束 |
| `set_zero_reference` | 维护模式软件标零。网页以状态中的 `mechanical_zero_joints_deg` 为参考角，通过 `reference_joint_positions_deg` 传入六个关节角（°）。现场确认后将 `reference_pose_confirmed` 设为 true，采集成功返回六轴原始协议角和软件零偏 |
| `movej` / `movejs` / `movel` | 对应 ROS MoveJ / MoveJs / MoveL |
| `preview_motion` | joint/output/ik/lin 只读预览 |
| `enable_motor` / `disable_motor` / `reset_motor` / `reboot_motor` | 管理服务；reset 为清错，reboot 为选定电机重启 |
| `stop_motion` / `motor_stop` | 力矩输出时请求撤力。位置运动时取消任务并请求保持。维护点动时转给 AxisTest 停止服务 |
| `set_teaching` | 显式进入/退出实机拖拽示教 |
| `axis_test` / `axis_test_heartbeat` / `axis_test_stop` | 维护模式的电机或关节方向点动 |
| `torque_start` / `torque_heartbeat` / `torque_stop` | 普通模式支持六轴关节力矩，普通和维护模式均支持单电机恒力矩 |
| `point_list` / `point_save` / `point_delete` | 点位库读取、存储和删除 |

网页目标使用 °、mm，网关转换为 ROS 动作的 rad、m。RPY 使用固定轴 XYZ，即 `Rz(yaw) Ry(pitch) Rx(roll)`，坐标系为 base_link，控制点为 tool0。返回的预览轨迹 TCP 路径使用 m，渲染时按米制读取。请求字段定义见 `protocol.py` 和 `commands.py`，调用示例可查阅 `test/`。

进程入口是 `pi_arm_websocket.gateway:main`。`gateway` 管理连接，调用 `commands` 分发请求、通过 `ros_bridge` 访问 ROS，再由 `state_payload` 将反馈快照转换为网页消息。

运动响应中的 `task_id` 用于跟踪任务，后续 `state` 提供执行进度和终态。目标接受或任务号获取超时时，网关会处理迟到响应，并请求取消已接受的目标。

### 力矩控制

`torque_start` 支持两种参数。普通模式用 `{"joint_torques_nm":[1,2,3,1,1,1]}` 指定 J1～J6 的有符号关节力矩，单位为 N·m。普通和维护模式都可以用 `{"motor_id":4,"torque_nm":-0.5}` 指定单个 CAN ID 和减速器输出轴力矩。只读网关拒绝所有力矩命令。旧的 `axis_test` 力矩参数已移除。

启动成功返回 `session_id`，此时尚未施力。假设编号为 7，按住时从同一连接每 100 ms 发送 `torque_heartbeat`，参数为 `{"session_id":7}`。六轴模式每次心跳向 [ROS 2 力矩控制器](../pi_arm_hardware/README.md#关节力矩控制) 发布带时间戳和递增序号的目标。树莓派按本地控制周期持续换算。单电机模式通过服务续期。松开立即发送带相同编号的 `torque_stop`，断线也会请求停止。

心跳响应表示网关已处理请求。实际输出请检查 `state.torque` 中的 `active`、`streaming`、`sequence`、`cycles` 和 `status`。关节模式另有 `joint_active`、`joint_torques_nm` 和按 `motor_ids` 顺序的 `targets_raw`。输出力矩估算使用 `iq_raw[i] × amps_per_count × nm_per_amp[i]`，实测张力须另行采集。

`state.torque.drums` 按 J1～J6 顺序给出 `joint`、物理 `motor_id` 和 `radii_mm`。J6 的两个半径依次对应 A、B 绳槽。网页[绳索预紧](../../web/README.md#绳索预紧)将预设换算为带符号的 `torque_nm`，复用单电机请求、心跳和停止接口。

## 点位数据与精度

默认文件是 `~/.local/share/pi_arm/points-real.json` / `points-mock.json`，也可指定 `points_file`；最多 500 个点、2 MiB、名称唯一。变更携带库 `revision`，并发冲突要求刷新；损坏文件保留原内容并报错。

点位包含类型、来源、values、坐标系/单位、关节顺序、模型哈希、标定 ID、时间等。选择反馈来源时，服务端采集有效、新鲜、静止的数据，并附原始协议角和 ROS 时间；选择模型预览来源时，保存当前预览目标。执行点位时由 manager 检查限位及规划条件。

点位与常用角度/XYZ/RPY 的网页输出保留最多三位小数；磁盘原始存档、ROS/CAN、弧度诊断、四元数和时间保留内部精度。`base_frames` 使用同一帧关节反馈计算 FK。

步骤程序和重复循环由树莓派执行服务调度，网页断线后继续。Python 控制会话、请求去重、运行历史与完整参数见 [执行接口](../../docs/execution.md)。点位支持 `point_update`、`point_import`（先预检再提交）和 `point_export`（返回完整精度的 JSON 文本）。网页操作见 [web/README.md](../../web/README.md)。

## 验证

`test/` 覆盖请求校验、模式门禁、单位、预览、任务超时、点位持久化/并发/损坏保护、FK 等。离线 UI 与 mock 端到端入口见 [scripts/README.md](../../scripts/README.md)。
