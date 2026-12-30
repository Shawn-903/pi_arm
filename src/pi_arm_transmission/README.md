# pi_arm_transmission

C++17 绳索运动学库，可由 ROS 节点或独立程序调用。位置正解把关节角 `q` 换算为**模型输出轴角** `phi`，反解则由 `phi` 求 `q`；还提供速度换算、雅可比矩阵（Jacobian）和输出轴限位检查。位置数组使用 rad，速度数组使用 rad/s；电机协议角和零偏由上层先换算成模型输出轴角再传入。

## 模块与约定

- [cable_kinematics.hpp](include/pi_arm_transmission/cable_kinematics.hpp)、[cable_kinematics.cpp](src/cable_kinematics.cpp)：公共六维接口及公式。
- [config_loader.cpp](src/config_loader.cpp)：YAML 加载与参数验证。
- 源配置：[cable_kinematics.yaml](../pi_arm_description/config/cable_kinematics.yaml)。安装方向和零偏见 [硬件配置](../pi_arm_hardware/config/README.md)。

关节数组顺序为 `[joint_01, joint_02, joint_04, joint_05, joint_06, joint_09]`；输出数组按 CAN1–6。q3、q4、q5 为两级总角，每级取总角的一半。名义模型和标定模型共用此约定。

`output_directions` 乘整条绳索方程，含其 J2 补偿项；`coupling_sign` 只影响该补偿项。`swap_wrist_channels=true` 时 CAN4 行使用 q5，CAN5 行使用 q4；YAML 中 joint_05/joint_06 几何键仍表示原 CAN4/CAN5 行。

## 程序调用

C++ 程序包含 `pi_arm_transmission/config_loader.hpp` 和 `pi_arm_transmission/cable_kinematics.hpp`，链接 `pi_arm_transmission` 库。典型调用顺序如下：

1. `load_cable_kinematics_config(path)` 读取 YAML，返回 `CableKinematicsParameters`；用它构造 `CableKinematics`。
2. 将角度放入 `Vector6`，调用 `joint_to_output_position(q, phi)` 或 `output_to_joint_position(phi, q)`，结果写入第二个参数。
3. 检查返回的 `KinematicsStatus` 对象：`ok()` 为真时使用输出；失败时通过 `error`、`axis` 和 `value` 定位原因，`to_string(error)` 提供错误名称。
4. 速度换算使用当前位置和速度作为输入，调用 `joint_to_output_velocity` 或 `output_to_joint_velocity`；`jacobian(q, matrix)` 返回当前位置的速度映射矩阵。

配置读取和模型构造通过异常报告无效参数，运行时换算通过状态值报告错误。目标和反馈的限位检查方法见下方 [限位与轨迹时间](#限位与轨迹时间)。完整调用可参考 [库测试](test/test_cable_kinematics.cpp) 和 [硬件后端](../pi_arm_hardware/src/backend.cpp)。

## 名义模型

以下公式使用包内名义参数。加载实机标定文件时，半径和比例取自该文件。角度单位为 rad，几何半径单位为 mm。

```text
A = (28.5 + 23.25) / (2 * 16.25)
B = 28.5 / 16.25
C = 33.94 / 16.25
K = (20.25/12.25 + 28.5/17.25) / 2

phi1 = -(19.75/16.25) * q1
R2 = 57.5 / 32.5
phi2 = R2 * q2
phi3 = -A*q3 + B*q2
phi4 = -C*sin(q5/2) - B*q2
phi5 =  C*sin(q4/2) + B*q2
phi6 = -q6 + K*q2
```

J3 两级各转 q3/2，两段绳长相加。腕部按每级角度计算弦长。第六轴使用两条支路比例的平均值，配置一致性容差 1e-3 接受当前制造尺寸的微小差别，并可调用 `axis6_residual` 检查两支路绳长残差。

反解先求 q1、q2，再求耦合项：

```text
q1 = -phi1 / (19.75/16.25)
q2 = phi2 / R2
q3 = (B*q2 - phi3) / A
q4 = 2*asin(( phi5 - B*q2) / C)
q5 = 2*asin((-phi4 - B*q2) / C)
q6 = K*q2 - phi6
```

反解使用 asin 主分支并检查定义域。模型按定长绳索、无间隙传动和 URDF 随动关系计算。

### J2 回差补偿

实机 `can0` 的常规控制默认启用 [J2 运动补偿](src/cable_motion.cpp)。保留原来的启动命令即可。需要对比时，在同一启动命令后加 `use_j2_compensation:=false` 关闭。模拟、方向测试和标零流程沿用基础模型。零位和打包姿态对应的电机参考值不变。

硬件每次读取 CAN2 反馈后计算 J2，再用补偿后的关节角解算 J3～J6。网页、SDK、轨迹规划和到位判断使用同一组关节角。`/pi_arm/predicted_joint_states` 同步发布这组角度，单位 rad。电机原始反馈与模型输出轴角保持原值。

[J2Prediction](include/pi_arm_transmission/j2_prediction.hpp) 在每个反馈流内保存上一帧的位置和回程权重。下式中所有角度用度，x 是上文反解得到的 q2，已包含电机方向、减速比和零偏。

```text
x = phi2 / R2
w = clamp(w + (x_prev - x) / 4, 0, 1)
q2_pred = (1 - w) * S_up(x) + w * S_down(x)
x_prev = x
```

增角时 w 减小，减角时 w 增大，静止时保持。行程中间启动或 CAN2 反馈过期后重新收到有效位置，先取 w = 0.5。4° 是暂定的换向过渡行程。到 0° 时 w 置为 0，到 100.7° 时 w 置为 1。

下发运动时，给定目标关节角，用二分法求使 q2_pred 等于目标的 x，再令 phi2 = R2 × x。每次试算都从同一份实测历史出发。CAN3～6 的耦合项使用目标关节角。预览和轨迹限速在独立历史副本上计算，限速使用各段的逆斜率上界。编码后再反算一次关节角检查限位。仅有效反馈更新实机历史。

[参数表](../pi_arm_hardware/config/j2_prediction.yaml)的两列分别为 x 和对应的 J2 预测角。加载时对两个方向分别求自然三次样条。相邻节点间用 `t = x - x_i` 计算 `a + b*t + c*t² + d*t³`。最后一个增角测点到打包姿态单独使用一段切线连续的三次曲线。运行时只需要电机反馈。

2026-12-16 大臂靶球记录包含 49 个增角点和 35 个减角点，采集时 J3 约为 0°。由最靠近零位的 5 个增角点拟合直线，得到 x = 0 时跟踪仪相对转角为 −2.066239°。两组相对转角均加 2.066239°，增角曲线固定通过 (0°, 0°) 和 (100.7°, 100.7°)。软件零位与实物零位的绝对误差尚未实测。

减角曲线在约 28°～96° 有实测数据。两端缺测区沿用增角曲线，把边界处的回差按 `s²(3−2s)` 收至零，s 从姿态约束点的 0 变到测量边界的 1。x 小于 0° 或大于 100.7° 时保留原值。缺测段、中途换向及其他负载下的精度待复测。

速度关系为 `phi_dot = J(q) * q_dot`。Jacobian 的非零项：

```text
J11 = -19.75/16.25; J22 = R2
J32 = B;          J33 = -A
J42 = -B;         J45 = -C*cos(q5/2)/2
J52 = B;          J54 =  C*cos(q4/2)/2
J62 =  K;         J66 = -1
```

速度反解按位置反解顺序扣除 J2 项，再除自身增益；cos 接近零时返回奇异诊断。非有限输入、输出轴超限、asin 定义域与配置错误都应显式上报。

## 限位与轨迹时间

第 4 版绳索配置中的参考关节角使用总角。加载第 3 版标定文件时，若有相对行程的参考角，程序自动换算 J3～J5。半径、通道和电机方向保持原值。

每次加载绳索配置，程序按当前几何参数和 `output_limits.joint_limits_from` 指定的 URDF 重算六个输出轴的理论行程。计算覆盖六个关节上下限的 64 种组合、腕部通道交换、J2 耦合和 J6 两条支路，结果向外取整到 0.001 rad。

`motor_01` 到 `motor_06` 可以逐轴指定保护行程。指令限位取理论行程与该轴保护行程的交集。已有配置中的上下限是模型减速器输出角，单位为 rad。填写 `output_limits.relative_to_joints_deg` 时，六个关节角按 J1 到 J6 排列，所列各轴的保护上下限表示相对该参考姿态的有符号输出轴行程。更新绳索参数后，加载器用新模型计算参考姿态对应的输出角。

以下两条命令均按 CAN1 到 CAN6 输出六行，每行是下限和上限，单位为 rad。

```bash
pi_arm_output_limits --theoretical "$model"  # 当前模型的理论行程
pi_arm_output_limits "$model"                # 控制器采用的指令限位
```

`check_output_position_limits` 检查目标输出轴角；`check_output_feedback_limits` 将关节容差经耦合传播到反馈输出包络。调用方在反解后继续检查各关节限位。

manager 用 `abs(J(0))` 作为线性插值段的保守速度界，并按协议编码后的有效输出轴速度延长时间。例如打包到零位时 CAN3 输出需走约 449.215°，输出轴上限 5°/s 时至少需要约 89.843 s，整段轨迹按该速度约束同步执行。

## 腕部实机核验

腕部名义几何半径为 33.94 mm。上式中 `C = 33.94 / 16.25` 使用包内默认值。代码把腕部的 `joint_radius_mm` 直接乘以 `sin(q/2)` 求绳长变化，字段在这里表示弦长系数。若采用单弦几何 `ΔL = 2 R sin(q/2)`，33.94 mm 半径对应的系数为 67.88 mm。实机拟合值还可能包含走绳、卷筒等影响。仅凭同一套公式生成的指令和反解角度，无法确定实物半径或关节精度。改动系数会改变电机行程，实物核验见下文及[离线工具](../../scripts/arm_id/README.md)。

单独改变 J4 或 J5 时，法兰弯曲角约等于该关节总角的绝对值。组合弯曲通过三维姿态计算。以 link_04 +X 与 tool0 +Z 的夹角为例：

| J4 | J5 | 模型总弯曲约值 |
| --- | --- | --- |
| 20° | 0° | 20.000° |
| 0° | 20° | 20.001° |
| 20° | 20° | 28.213° |
| 40° | 40° | 55.983° |
| 60° | 60° | 82.820° |

上表为模型计算值。与实物对照时，按以下步骤采集和分析：

1. 测量实际前臂轴与法兰法向的夹角，作为总弯曲角。核对当前软件零点，采集起点和回程数据以识别零偏变化。
2. 尽量单独改变 J4 或 J5，再做组合动作；保持其他自由度尽量不动。单轴正确而组合不符，检查交叉绳路与闭环几何。
3. 分别测量近端和远端铰链角，核对每级的半角关系、局部转轴和零位变换。
4. 对输出轴做独立标记，检查 CAN4/5 的 `abs(delta_protocol/delta_output)=6`；用角度增量消除零偏影响。
5. 保持腕部相对前臂姿态，改变 J2，检查导向耦合；比较正反接近、负载与大角度数据，区分回差/伸长与公式非线性问题。

一组基础数据包含起点、小/中/较大角度和回到起点共五个样本。每个样本保存原始协议角、软件偏移、模型输出角、q、标定 ID，以及外部测得的总弯曲角、方向和负载。软件数据通过网页诊断导出，现场测量单独记录，按同一采样点对应保存。

## 标定模型的回差补偿

用启动参数 `cable_kinematics_file` 选择带 `cable_kinematics.backlash` 的标定文件。省略此段时沿用原有传动公式。切换时按打包参考重算软件偏置，保留标零文件。

J3、J4、J5 各自设置 `half_gap_output_rad`（减速器输出轴半回差，弧度）和 `lower_deg`、`upper_deg`（关节总角，度）。区间外经 `fade_deg` 逐步减到零。J2 由 `shoulder_fade_start_deg` 增至 `shoulder_fade_end_deg` 时同步减小补偿，打包位归零。

先扣除肩部联动，得到各轴自身的理论输出角 u。每次读取反馈时，将上次偏置加上 u 的变化量，限制在当前正负半回差内。发送目标时加上这一偏置，解算反馈时对同一关系求逆。重启后首帧偏置从零开始，预览不改变历史。

## 验证

`test/test_cable_kinematics.cpp` 覆盖正反解、速度/Jacobian 有限差分、方向组合、腕部交换、定义域、奇异点和边界；`test/test_config_loader.cpp` 验证 YAML。执行方式见 [scripts](../../scripts/README.md)。
