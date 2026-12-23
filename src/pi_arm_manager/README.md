# pi_arm_manager

正常控制模式的任务与运动管理节点 `pi_arm_manager_node`。它接收上层动作/服务，检查当前状态，规划或生成轨迹，再交给关节轨迹控制器（JointTrajectoryController，简称 JTC）执行。manager 根据硬件反馈独立核验到位结果。

## 控制流程

1. 读取 `/pi_arm/hardware_state`，通过 [state_aggregator.hpp](include/pi_arm_manager/state_aggregator.hpp) 发布 `/pi_arm/state`。
2. 互斥接收 DirectMove / MoveJ / MoveJs / MoveL；起点可使用反馈容差，目标使用标准关节限位和输出轴限位。
3. `prepare_trajectory` 根据绳索雅可比矩阵（关节速度到输出轴速度的映射）、协议速度分辨率与关节速度上限延长轨迹时间。计算采用雅可比绝对值的保守上界；耗时最长的输出轴决定整段同步运动时间。
4. 获取本次位置写入租约，通过 `/joint_trajectory_controller/follow_joint_trajectory` 执行；用户取消/停止先关闭硬件轨迹写入并确认当前位置保持，再取消控制器目标。
5. JTC 确认终点位置后，manager 用连续的六轴反馈核验停稳。硬件确认保持最终目标后，用应答之后的新反馈复核一次，再返回成功。

启用回差补偿时，计时按各段去掉 J2 耦合后的本轴行程检查补偿区间。全段位于区间外或肩部已完全退坡时，省去该轴的额外回差余量。区间内保留收紧和肩部退坡的速度上界。

单目标直线在 J3 回差区边界分段。启用 J2 补偿时，按 J2 约 2° 的标定间距进一步细分，分别计算每段的最大逆斜率。所有插点保持在原关节直线上。起点超出标准限位、仍在反馈容差内时保留原分段。已有多点轨迹沿用各自的分段。预览与执行共用此计算。

控制器随 `/pi_arm/state` 上报本次加载的绳索模型文件名、J2 补偿和 J3–J5 回差补偿开关。WebSocket 状态中的 `cable_profile` 使用同一帧信息。

关节目标接受模型上下限。单位换算在端点产生的 1e-9 rad 以内尾差取模型端点。DirectMove 和 MoveJ 的部分关节目标从本次反馈补齐其余关节。每段轨迹在下发前检查绳索输出轴的端点和段内极值，包括腕部正弦传动与 J2 耦合产生的极值。

## 到位与保持

[manager.yaml](../pi_arm_bringup/config/manager.yaml) 中的到位参数用于全部六个关节。每个 0.5 s 窗口至少要有四份六轴均已更新的反馈。到位前，反馈中断或过期会让窗口重新积累。

| 判据 | 默认值 | 检查内容 |
| --- | --- | --- |
| 目标误差 | ±0.2° | 逐帧检查实测关节角与轨迹终点之差 |
| 角度跨度 | 0.03° | 每个关节窗口内最大值与最小值之差 |
| 漂移 | 0.02°/s | 拟合斜率绝对值超限、实际跨度超过速度阈值乘以窗口时长，且线性拟合决定系数达到 0.90 时判为漂移 |
| 持续速度 | 0.02°/s | 整个窗口内速度同向且持续超限时阻止到位 |

控制器与 manager 共用计划终点后的 10 s 到位时间。若控制器提前完成，从完成时开始计时。到位超时会请求保持当前位置，任务记录阻塞原因。规划结果等待使用独立的 `motion_timeout_sec`，默认 120 s。

到位、会话保持及两次手动步进之间的空闲阶段共用同一窗口。电机运动标志保留用于诊断。对于仍报告运动的关节，只有完整窗口内实测角度至少两次换向、累计行程达到窗口跨度的两倍，且六路输出轴都有有效测量时，才将该轴标志解释为小幅往返。每个报告运动的关节都要单独通过核验。目标误差、跨度、持续速度和漂移限制始终有效。每个输出轴还要通过以下检查。

- 按当前绳索模型换算到各关节的最大角度跨度不超过 0.03°。
- 整个窗口内持续同向的输出轴速度超过静止阈值（默认 0.01°/s）时，判为运动。
- 输出轴角度跨度超过静止阈值乘以窗口时长，拟合斜率绝对值超过静止阈值，且线性拟合的决定系数达到 0.90 时，判为单向漂移。

在等待、暂停和脚本两次调用之间，若检测到超差、持续运动、反馈失效或无法解释的运动标志持续满一个窗口，manager 将首次异常写入 `RobotState.hold_error` 并拒绝后续运动。手动步进结束后，控制器继续逐帧核对原目标。窗口超差或持续漂移时暂停接收新运动，反馈恢复并通过完整停稳窗口后重新就绪。断流、失能、标定变化和显式停止会清除原记录。没有有效到位记录时，首次取得控制权使用当前反馈作为参考，仍检查原始运动标志。电机管理使用独立的原始反馈检查，见[反馈运动状态](../pi_arm_hardware/README.md#反馈运动状态)。

到位超时或保持失败后，可在 manager 的 ROS 日志中搜索 `settling_window`。按控制器实例、任务编号和阶段定位记录。每行反馈包含采样时间、最旧反馈年龄、独立采样标记、首个运动关节、六轴目标误差和速度，以及各电机的 CAN 编号、运动标志、输出角、速度和最大关节增益。角度单位为 rad，时间单位为 s。反馈中断时保留中断前可用的样本。

`StopMotion` 在运动中、到点等待和空闲时都请求保持当前位置，适用于关节、输出轴、预设姿态及笛卡尔运动。取消、结果回调和任务清理共用停止策略，停止处理期间暂停接收新任务。迟到的控制器目标接受回包也会触发取消。保持未确认时禁止新运动，取消回调与任务清理沿用本次失败结果。真实硬件故障、断线或失能仍优先执行故障停止。

收到 SIGINT/SIGTERM 后，manager 按以下顺序退出：

1. 拒绝新任务；有活动动作或待完成的清理时，以故障停止方式释放运动租约。
2. 取消规划/控制器目标，保持 ROS 通信可用，等待工作线程和取消响应完成。
3. 关闭 ROS，再销毁 MoveIt 资源。

退出时，活动动作返回失败码 3104；已有硬件故障保留更高优先级。预览退出会取消正在进行的规划。若停止或取消未获确认，进程返回非零退出码，并在日志中记录原因。

## 接口与文件

`/pi_arm/control_session` 提供 acquire/renew/release。程序或 SDK 会话取得的令牌覆盖等待和暂停阶段，运动 Goal 的 `control_token` 必须与当前令牌相符。默认 3 s 未续租时撤销令牌并停止；StopMotion 同样撤销令牌。`RobotState.controller_instance_id` 用于区分重启前后的任务。执行器及客户端用法见 [执行服务](../../docs/execution.md)。

- [manager_node.cpp](src/manager_node.cpp)：动作、管理/停止服务、MoveIt/JTC 客户端、预览和执行主逻辑。
- [trajectory_preparation.cpp](src/trajectory_preparation.cpp)：轨迹时间校验及关节/输出轴限速计算，使用节点取得的起点快照和模型限位；锁、租约和控制器提交仍由节点管理。
- [direct_move_validation.hpp](include/pi_arm_manager/direct_move_validation.hpp)：关节顺序、限位、目标完整性及轨迹校验。
- [arrival_check.hpp](include/pi_arm_manager/arrival_check.hpp)：目标误差、速度、新鲜度与稳定到位判断。
- [management_gate.hpp](include/pi_arm_manager/management_gate.hpp)、[motion_stop_reason.hpp](include/pi_arm_manager/motion_stop_reason.hpp)：管理互斥与退出原因。
- [manager.launch.py](launch/manager.launch.py)：节点入口，正常运行由 bringup 统一提供模型与规划参数。

上层程序通过 [interfaces](../pi_arm_interfaces/README.md) 中的动作提交运动目标，跟踪任务反馈和结果；通过 `StopMotion` 服务请求停止。`/pi_arm/preview_motion` 返回计算结果供显示：joint/output 使用 DirectMove 插值，ik 调用 `/compute_ik` 求端点解，lin 规划 Pilz 路径。正式执行时从最新反馈起点重新生成轨迹。

编写运动程序时，先按根 README 启动正常控制链，并让客户端使用相同的 `ROS_DOMAIN_ID` 和工作区环境。读取 `/pi_arm/state` 确认状态，经 `/pi_arm/enable_motor` 使能后，将目标发送到所需的动作入口。

普通关节插值使用 `/pi_arm/direct_move`：按 [主动关节顺序](../README.md#坐标和数据约定) 填写 `joint_names` 和 `positions`，位置和 `max_velocity` 分别使用 rad、rad/s；`output_space=false` 表示关节目标。通过动作反馈的 `task_id` 跟踪任务，并读取最终结果的 `success`、`code` 和 `message`。服务路径和动作类型见 [接口表](../pi_arm_interfaces/README.md)。

清错服务按所选电机检查新鲜、静止反馈，其他电机暂时失联时仍可对在线电机清错；活动任务、已知运动或停止未确认时会拒绝请求。使能、失能和重启继续检查整臂反馈与静止状态。`/pi_arm/hardware/*` 是供 manager 使用的内部管理接口。

## 验证

本包 `test/` 覆盖到位、目标、状态聚合、管理门禁和停止原因。`scripts/test_arrival_integration.py` 在隔离 ROS 域 82 用合成反馈验证静止抖动、持续漂移、到位超时后的保持、运动停止、动作取消和硬件故障。完整链路使用 mock/vcan，见 [scripts](../../scripts/README.md)。

[test_manager_shutdown.py](../../scripts/test_manager_shutdown.py) 在隔离 ROS 域 98 检查运动中退出、租约申请中退出、迟到目标、规划/预览中退出、停止确认失败和空闲退出。先加载待测工作区，例如：`ROS_DOMAIN_ID=98 python3 scripts/test_manager_shutdown.py --case active --log-dir /tmp/manager-shutdown`。
