# Pi Arm

Pi Arm 是树莓派六自由度绳索机械臂的控制软件，目标环境为 Ubuntu 24.04 ARM64 / ROS 2 Jazzy，使用 SocketCAN、ros2_control 和 MoveIt 2。

网页控制台提供六轴状态与三维模型显示、关节与末端运动、有限步进、关节力矩、绳索预紧、点位管理、步骤程序和重复定位测试。Python SDK 可在 Windows 或树莓派中直接调用运动函数。可按用途选择模拟运行、只读监测、单轴方向测试或实机控制。

## 姿态约定

| 名称 | J1 至 J6 的关节角（°） |
| --- | --- |
| 机械零位（打包姿态） | `[0, 100.7, -171.2, 0, 0, 0]` |
| 零位 | `[0, 0, 0, 0, 0, 0]` |

J3、J4、J5 各由两级组成。网页、SDK 和 ROS 使用两级总角，每一级的转角幅值为总角的一半。例如 J4 从 −10° 到 +10°，总行程为 20°。六轴软件限位依次为 ±181°、±101.7°、±172.2°、±61°、±121°、±181°。实际可用行程还取决于机构、绳索和安装环境。

软件标零默认在机械零位采集编码器读数，计算并保存软件零偏。升级后重新加载网页。控制器读取旧版零点、点位和步骤程序时自动换算 J3～J5，保留原始电机读数和点位 ID。重新保存或导出点位和程序时使用第 2 版格式。已有脚本中直接写入的旧关节角、步长和按轴指定的角速度需将 J3～J5 乘 2 一次。笛卡尔位姿和电机角保持原值。

## 文档入口

| 需求 | 文档 |
| --- | --- |
| 安装、启动、停止、恢复版本 | 本文件 |
| 网页操作、三维预览、示教、重复定位测试 | [web/README.md](web/README.md) |
| Python 脚本运动控制、安装与示例 | [Python SDK](sdk/python/README.md) |
| 程序、控制会话、暂停停止、记录与接口 | [执行服务](docs/execution.md) |
| 控制架构、包索引、开发约定 | [src/README.md](src/README.md) |
| 构建、测试脚本与隔离测试环境 | [scripts/README.md](scripts/README.md) |
| CAN 原始协议、标定证据、传动模型 | [docs/README.md](docs/README.md) |
| 当前标定、坐标换算及配置维护 | [硬件配置 README](src/pi_arm_hardware/config/README.md) |
| 软件标零、标定姿态采样、Python 任务调用和命令行 | [pi_arm_tasks](src/pi_arm_tasks/README.md) |

## 安装与构建

在树莓派上安装 ROS 2 Jazzy 并配置其软件源，再在项目根目录执行。以下命令以 `/home/cr/pi_arm` 为项目路径，使用时按实际位置替换：

```bash
cd /home/cr/pi_arm
bash scripts/install_dependencies.sh
bash scripts/build.sh
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

依赖脚本使用 sudo 安装系统包。构建采用 `colcon build --symlink-install`，并从 Xacro 导出网页模型。日常重新构建执行 `bash scripts/build.sh`；静态网页文件修改后刷新浏览器即可。新开终端运行 `ros2` 命令时，先执行上面的两条 `source` 命令，加载 ROS 和本项目的包。

## 选择启动模式

`start_web.sh` 同时启动 ROS 服务和网页 HTTP 服务，默认使用 mock 模拟后端。同一 CAN 接口只运行一个驱动实例，切换模式前先停止上一实例。

首次熟悉项目可从 [模拟运行](#模拟运行) 开始，体验连接、设置目标和查看任务结果。连接实物后，可先用只读监测查看反馈，再按需要进入正常控制或单轴方向测试。`commissioning` 是维护模式的名称。

### 实机正常控制

供电和 CAN 就绪、已完成软件标零后，在树莓派启动实机控制。

```bash
bash scripts/start_web.sh hardware_type:=real allow_real_control:=true
```

实机控制、只读监测和软件标零优先读取本机接口对应的绳索配置，例如 `~/.local/share/pi_arm/kinematics/can0.yaml`。缺省时使用包内名义模型。启动参数 `cable_kinematics_file` 可以指定要对比的模型。模型在服务启动时加载。

标零时，停止占用 CAN 的服务，将实物放到打包姿态并保持静止，执行 `bash scripts/zero_reference.sh --confirm-reference`。实机启动自动读取 `~/.local/share/pi_arm/software-zero-can0.yaml`。文件丢失时可在同一姿态重新采集。其他已知姿态见[标零步骤](src/pi_arm_tasks/pi_arm_tasks/zero_reference/README.md)。

DirectMove、输出轴和预设姿态使用关节插值，执行前确认沿途空间。笛卡尔 LIN 规划末端直线路径，并按已建模场景检查碰撞。

### 只读监测

```bash
bash scripts/start_web.sh --monitor
```

用于查看电机反馈和诊断信息。标定无效时仍可查看原始电机数据。

### 单轴方向测试

```bash
bash scripts/start_web.sh --commissioning
```

用于核对电机、关节方向及执行单轴小步测试，网页操作见 [方向测试](web/README.md#方向测试)。

### 模拟运行

```bash
bash scripts/start_web.sh hardware_type:=mock
```

mock 后端在内存中生成电机反馈，用于调试控制流程和网页交互。打开 [网页控制台](#打开网页与停止) 并连接后，后端类型应显示 `mock`，六轴状态和模型随模拟反馈更新。点击“所有电机使能”，在关节控制面板设置目标并执行，可观察模型运动和任务结果。

与正在运行的实机并行开发时，应使用独立 ROS 域及端口：

```bash
ROS_DOMAIN_ID=81 PI_ARM_WEB_PORT=8001 bash scripts/start_web.sh \
  hardware_type:=mock websocket_port:=8766 \
  points_file:=/tmp/pi-arm-mock-points.json
```

对应网页：`http://树莓派IP:8001/control.html?ws=ws://树莓派IP:8766`。虚拟 CAN 的准备与测试见 [scripts/README.md](scripts/README.md)。

## 打开网页与停止

在浏览器打开 `http://192.168.2.110:8000/control.html`，点击“连接”。网页默认连接 `ws://192.168.2.110:8765`，也可以修改“控制器”地址或在页面网址中指定 `?ws=...`。三维模型通过该 HTTP 页面加载。实机控制时，先核对标定、六轴反馈和控制许可，再手动使能。详细操作见 [web/README.md](web/README.md)。

普通可写 CAN 模式支持[六轴关节力矩](web/README.md#六轴关节力矩)。打开“力矩与方向”可使用关节力矩、单电机恒力矩和[绳索预紧](web/README.md#绳索预紧)。原生 ROS 2 客户端通过[关节力矩控制器](src/pi_arm_hardware/README.md#关节力矩控制)发布六维目标。位置与力矩输出互斥，撤力后需重新发起位置任务。

`PI_ARM_WEB_PORT` 设置 HTTP 端口；普通控制和方向测试模式可用 `websocket_port` 设置 WebSocket 端口。点位文件用 `points_file` 指定。

控制页面部署在可信隔离网络中，由操作者管理访问。普通轨迹由后端执行，网页断开后可能继续到目标；结束操作前先停止运动并核对结果。重复测试的断连处理见 [网页说明](web/README.md#重复定位测试)。

- **停止运动**：点击网页“停止运动”，请求取消当前任务并保持当前位置，随后核对结果；故障或失联时需按诊断处理。紧急情况下使用现场物理急停措施。
- **停止程序**：先结束测试或运动并支撑机械臂，再在启动终端按 `Ctrl+C`。服务退出会释放位置闭环。
- **更新后端**：停止旧服务，构建，再按上述命令启动。
- **更新前端**：刷新网页。关联脚本有版本化 URL；若界面混用旧资源，按 `Ctrl+F5`。程序与重复测试记录保存在树莓派，可在运行记录中查询和导出。

## CAN 与启动排查

先完成 CAN 板卡驱动及所需设备树配置，确认系统已识别 `can0`。接口需要配置时，先停止运动及占用该接口的程序，再执行：

```bash
sudo bash scripts/setup_can.sh real can0 1000000
```

该命令将接口设为 1 Mbit/s 并重启接口。读取状态可用：

```bash
ip -details -statistics link show can0
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 node list
ros2 control list_controllers
ros2 topic echo /pi_arm/state --once
```

| 现象 | 优先检查 |
| --- | --- |
| 网页无法打开 | HTTP 启动终端、主机 IP、8000 端口及网络 |
| 页面可打开但无法连接 | WebSocket 地址/8765 端口、网关进程；HTTP 与 WS 是两个服务 |
| 六轴掉线或反馈过期 | CAN 接口、供电、驱动占用与启动日志 |
| `CALIBRATION_INVALID` | 核对零点文件、当前 CAN 接口和关节映射；显式指定历史打包标定时核对其批准状态及模型指纹。见[配置说明](src/pi_arm_hardware/config/README.md) |
| 有反馈但运动不可用 | 启动模式、使能、示教状态、控制许可、活动任务及关节轨迹控制器（JTC）是否 active |
| 回零看起来很慢 | 同时检查关节速度与输出轴限速，绳索耦合会延长整臂同步时间 |

启动日志在终端，ROS 日志通常在 `~/.ros/log/`，构建和测试日志在工作区 `log/`。零点与参考配置见 [硬件配置](src/pi_arm_hardware/config/README.md)。

## 备份与恢复

当前发布版本为 `V0.75`。项目使用 `main` 和工作分支 `refactor/code-organization`。版本规则及更新记录见[版本管理](docs/versioning.md)。

历史重复定位测试 1.0 的恢复标签为 `repeatability-v1.0`（`95b65be`），本轮重构前基线为 `baseline/pre-refactor-20261116`（`7010186`）。

恢复版本前，先停止服务，提交或另行保存未提交修改：

```bash
git fetch origin --tags
git switch --detach V0.5
bash scripts/build.sh
```

恢复后按对应版本的说明启动，并核对实物参考姿态。查看历史代码也可创建独立工作区：

```bash
git worktree add --detach ../pi_arm-V0.5 V0.5
```

返回主分支使用 `git switch main`，继续开发使用 `git switch refactor/code-organization`。新克隆后首次进入工作分支使用 `git switch --track origin/refactor/code-organization`。旧阶段标签 `v0.1.0-stage1`、`v0.2.0-viewer-baseline` 用于历史追溯。

每批改动在工作分支单独提交，相关测试通过后快进合入 `main`，用标签记录恢复节点。未跟踪的本地文件另行备份。开发约定见 [src/README.md](src/README.md)。

| 数据 | 保存位置与恢复方式 |
| --- | --- |
| 源码、配置、接受的标定 | Git；标定数据与 `.cable.yaml` 必须配套 |
| 软件零点 | 默认备份并还原 `~/.local/share/pi_arm/software-zero-can0.yaml`。启动后核对六轴反馈与实物姿态 |
| 点位库 | 默认 `~/.local/share/pi_arm/points-real.json` / `points-mock.json`；网页导出备份，停止服务后恢复到相应 `points_file` |
| 实机运行与重复测试记录 | 树莓派 `~/.local/share/pi_arm/execution-real.sqlite3` 持久保存。普通手动成功保留 7 天，其余普通手动记录 30 天，普通 SDK 和程序记录 90 天。实验、重复定位和停止未确认记录长期保留。详见[保留、自动维护与恢复](docs/execution.md#实机运行记录保留与恢复) |
| ROM 零点、绳索张紧状态 | 记录实物状态，恢复时在现场核对 |
| `build/`、`install/`、`log/`、`web/model/` | 本机构建产物，停机后按需清理和重建 |

## 开发验证与使用范围

用[六电机运行力矩采集](scripts/README.md#六电机运行力矩采集)同步记录关节角、速度、编码器、Iq 和估算输出轴力矩，支持按时间段离线统计。普通启动默认 [100 Hz](src/pi_arm_bringup/README.md#控制与采集频率)，需要 50 Hz 时在启动命令后加 `control_rate_hz:=50`。

包测试、离线浏览器和 vcan 测试入口见 [scripts/README.md](scripts/README.md)。

绳索模型、机械模型和测量资料见 [技术文档](docs/README.md)。
