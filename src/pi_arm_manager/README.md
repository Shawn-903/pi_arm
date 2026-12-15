# pi_arm_manager

正常控制模式的任务与运动管理节点 `pi_arm_manager_node`。它接收上层动作/服务，检查当前状态，规划或生成轨迹，再交给关节轨迹控制器（JointTrajectoryController，简称 JTC）执行。manager 根据硬件反馈独立核验到位结果。

## 控制流程

1. 读取 `/pi_arm/hardware_state`，通过 [state_aggregator.hpp](include/pi_arm_manager/state_aggregator.hpp) 发布 `/pi_arm/state`。
2. 互斥接收 DirectMove / MoveJ / MoveJs / MoveL；起点可使用反馈容差，目标使用标准关节限位和输出轴限位。
3. `prepare_trajectory` 根据绳索雅可比矩阵（关节速度到输出轴速度的映射）、协议速度分辨率与关节速度上限延长轨迹时间。计算采用雅可比绝对值的保守上界；耗时最长的输出轴决定整段同步运动时间。
4. 获取本次位置写入租约，通过 `/joint_trajectory_controller/follow_joint_trajectory` 执行；用户取消/停止先关闭硬件轨迹写入并确认当前位置保持，再取消控制器目标。
5. JTC 确认终点位置后，manager 用连续的六轴反馈核验停稳，同时等待关节和电机运动标志清除。硬件确认保持最终目标后，用应答之后的新反馈复核一次，再返回成功。

关节目标接受模型上下限。单位换算在端点产生的 1e-9 rad 以内尾差取模型端点。DirectMove 和 MoveJ 的部分关节目标从本次反馈补齐其余关节。每段轨迹在下发前检查绳索输出轴的端点和段内极值，包括腕部正弦传动与 J2 耦合产生的极值。

## 到位与保持

[manager.yaml](../pi_arm_bringup/config/manager.yaml) 中的到位参数用于全部六个关节。每个 0.5 s 窗口至少要有四份六轴均已更新的反馈。到位前，反馈中断或过期会让窗口重新积累。

| 判据 | 默认值 | 检查内容 |
| --- | --- | --- |
| 目标误差 | ±0.2° | 逐帧检查实测关节角与轨迹终点之差 |
| 角度跨度 | 0.03° | 每个关节窗口内最大值与最小值之差 |
| 漂移 | 0.02°/s | 拟合斜率绝对值超限，且实际跨度超过速度阈值乘以窗口时长，判为漂移 |
| 持续速度 | 0.02°/s | 整个窗口内速度同向且持续超限时阻止到位 |

控制器与 manager 共用计划终点后的 10 s 到位时间。若控制器提前完成，从完成时开始计时。到位超时会请求保持当前位置，任务记录阻塞原因。规划结果等待使用独立的 `motion_timeout_sec`，默认 120 s。

会话在运动结束后沿用到位窗口，首步前以取得控制权时的位置为参考。超差、漂移、反馈中断或运动标志连续出现满一个窗口时，manager 在 `RobotState.hold_error` 记录首次异常并拒绝后续运动。停止或结束会话后清除本次监测状态。电机和关节运动标志的计算见[反馈运动状态](../pi_arm_hardware/README.md#反馈运动状态)。

`StopMotion` 在运动中、到点等待和空闲时都请求保持当前位置，适用于关节、输出轴、预设姿态及笛卡尔运动。取消、结果回调和任务清理共用停止策略，停止处理期间暂停接收新任务。迟到的控制器目标接受回包也会触发取消。保持失败返回 3006；硬件故障、断线或失能时，优先执行故障停止并报告原因。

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
