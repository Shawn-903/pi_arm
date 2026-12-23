# pi_arm_bringup

总启动包，装配模型、硬件插件、控制器、MoveIt、manager 与 WebSocket。整体启动命令、CAN 配置与端口设置统一见 [根 README](../../README.md)。

## 控制与采集频率

普通启动 `bringup.launch.py` 默认使用 `control_rate_hz:=100`，需要 50 Hz 时显式传入 `control_rate_hz:=50`。此参数同时设置 controller_manager 更新率和 CAN 反馈周期。两档均保留每周期、每轴的多圈角查询，速度取自电机状态 2 回包。

| 控制频率 | 多圈角 0x92 | 状态 2（含 Iq、转速） | 状态 1（含故障位） |
| --- | --- | --- | --- |
| 50 Hz | 每轴 20 ms 一次 | 每周期查询 0x9C | 每 100 ms 集中查询六轴 |
| 100 Hz | 每轴 10 ms 一次 | 按轴复用新的 0xA4 或 0xA1 回包，缺少时当轮查询 0x9C | 每轴 100 ms 一次，错开查询 |

查询顺序和补查条件见 [CAN 轮询](../pi_arm_can/README.md#反馈轮询)。插件在 read() 更新后唤醒独立发布线程，向 `/pi_arm/hardware_state` 发布最新快照。慢消费者可能漏帧。管理器汇总、网页推送、只读监测和轨迹控制器的状态发布有各自的频率。

独立监测和调试入口 `monitor.launch.py` 维持 50 Hz 的 CAN 轮询。切换普通控制频率需要重新启动控制服务。更换硬件或负载后应复核 CAN 应答、总线错误和周期超时。虚拟 CAN 不模拟实际线速和 SPI 延迟。采集与检查实际间隔见[力矩记录](../../scripts/README.md#六电机运行力矩采集)。

## 入口与配置

| 文件 | 作用 |
| --- | --- |
| [bringup.launch.py](launch/bringup.launch.py) | 正常 mock/real 控制链，包含 joint_state_broadcaster、joint_trajectory_controller。普通可写 CAN 后端还会加载 joint_effort_controller |
| [monitor.launch.py](launch/monitor.launch.py) | 只读硬件监测基础入口 |
| [monitor_web.launch.py](launch/monitor_web.launch.py) | 将只读硬件监测接入 WebSocket，供网页查看反馈与诊断 |
| [commissioning_web.launch.py](launch/commissioning_web.launch.py) | 维护模式：方向测试、软件标零任务服务与 WebSocket |
| [controllers.yaml](config/controllers.yaml) | 默认控制频率 100 Hz、六轴顺序、轨迹和力矩控制器及 JTC 容差 |
| [manager.yaml](config/manager.yaml) | 默认到位容差 0.2°、连续稳定 0.5 s、收敛等待 10 s |

加载 ROS 和工作区环境后，可用 `ros2 launch pi_arm_bringup bringup.launch.py hardware_type:=mock` 启动模拟控制链。根目录的 `scripts/start_web.sh` 会调用相应 launch，并同时启动网页 HTTP 服务。

常用参数如下。`monitor_web` 和 `commissioning_web` 会包含 `monitor.launch.py`，可传入其中声明的硬件参数。查看完整参数及默认值可执行 `ros2 launch pi_arm_bringup bringup.launch.py --show-args`，其他入口替换其中的 launch 文件名。

| 参数 | 用途与适用入口 |
| --- | --- |
| `hardware_type` | 正常 bringup 的后端类型，默认 `mock`；`real` 使用实机后端 |
| `can_interface` | 实机或监测使用的 CAN 接口，默认 `can0` |
| `software_zero_file` | 自定义零点文件的绝对路径。实机默认按 CAN 接口自动选择 `~/.local/share/pi_arm/software-zero-can0.yaml` |
| `calibration_file` | 用于加载旧版基础标定或其中已批准的打包运动目标 |
| `allow_real_control` | 正常 bringup 的实机写入许可，需显式设置为 `true` |
| `use_rviz` | 正常 bringup 是否打开 RViz |
| `websocket_port` | 正常 bringup 和 commissioning 的 WebSocket 端口，默认 `8765` |
| `points_file` | 网关点位库路径；正常 bringup 和两个 web 入口均可指定 |

正常模式的轨迹控制器和[力矩控制器](../pi_arm_hardware/README.md#关节力矩控制)分别写入各自的接口，硬件后端只允许其中一种模式输出。只读与维护模式使用独立监测节点。维护模式的方向测试和软件标零通过各自服务执行。

控制器从专用 `robot_description` 话题加载模型，话题按硬件类型和 CAN 接口区分，对应本次启动选择的配置。

## 维护与验证

配置中的关节顺序与 URDF、MoveIt 和 manager 保持一致。启动后可用 `ros2 control list_controllers` 查看控制器是否处于 `active`，正常运动在轨迹控制器激活后开放。`test/test_bringup_launch_safety.py` 检查启动条件与模型隔离，运行方法见 [测试说明](../../scripts/README.md)。
