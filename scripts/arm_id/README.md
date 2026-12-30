# 关节力矩与末端误差的离线验证

在仓库根目录运行，依赖 Python 3.10 及以上、NumPy、PyYAML。程序只读文件，结果以 JSON 写到标准输出，无网络、ROS 或控制接口。所有角度均按[姿态约定](../../README.md#姿态约定)，J3、J4、J5 为复合总角。实验数据、标定和零点按[备份与恢复](../../README.md#备份与恢复)分开保管。

```bash
python3 -B -m unittest discover -s scripts/arm_id -t .
python3 -B -m scripts.arm_id --cable can0.yaml static holds.json --verify
python3 -B -m scripts.arm_id --cable can0.yaml static sweep.json --sweep 4 --next-run validation.json
python3 -B -m scripts.arm_id --cable can0.yaml holding train.json --joint 5 --test validation.json
python3 -B -m scripts.arm_id --cable can0.yaml quasistatic --train j2.json j3.json j4.json j5.json j6.json --test v236.json v236.json v4.json v5.json v236.json
python3 -B -m scripts.arm_id --cable can0.yaml transient R01/raw.csv --setup J1_restored --joint 1 --train 5 6 --test 7 8
python3 -B -m scripts.arm_id --cable can0.yaml dynamics trajectories.json
python3 -B -m scripts.arm_id --cable can0.yaml wrist pairs.json
python3 -B -m scripts.arm_id --cable can0.yaml endpoint tracker.json
python3 -B -m scripts.arm_id --cable can0.yaml accuracy paired.json
```

选择与采集时相同的绳路文件。仅支持 v3/v4、CAN4 驱动 J5、CAN5 驱动 J4 的当前拓扑。电机方向和协议角比例来自本版本 URDF。实机运行期间的零点、绳路、工具、负载、预紧和 J1 装配须分别记录。J1 已固定且脱索取 `setup=J1_detached`，J1 复原取 `J1_restored`。两组独立分析，脱索时排除 CAN1，固定 J1 坐标为零。

## 静态与低速扫描

- 输入为一次从零位出发并返回零位的完整实验。字段见 [fixture](test_arm_id.py)。`status=complete`，`model.joint_angle_convention=total`，`controller` 为控制器实例 ID 与绳路状态对象组成的数组。状态对象含配置名、J2 预测开关 `j2` 和回差开关 `backlash`。没有回差历史时拒绝启用回差的记录。
- `steps` 按 1 至 N 排序，`points` 从初始点 0 到 N。每点含目标、实测角、协议编码器角、Iq 原始码和按输出轴名义系数估算的力矩。每通道取同一约 3 秒、100 Hz 窗口的中位数。中途停止后恢复、`window.quality=holding_activity` 和审计中标记的点保留在输出，但不参与静态比较。运动段另行筛选。
- `--sweep J` 的 J 取 2～6，另需 `sweeps` 数组。每段只动一个关节，在零位处分段。记录 `step, joint, sign, bins`。每个 2° 区间内保留沿运动方向反馈速度大于 0.5°/s 的帧。每行依次为帧数、时间中位数（秒）、6 个总角（度）、6 个反馈速度（度/秒）、6 个 CAN Iq 原始码，各通道分别取中位数。仅使用距离两端至少 2°、方向一致、速度中位数 1.5～2.5°/s、至少 60 帧的区间。结果描述区间中位数，不能解释瞬时尖峰。
- 比较常数、sin(q)、cos(q) 三项与再加入速度符号的模型。按各段离零位最近端点的绝对角分组，正负对称且同范围的去程、回程一起留出。各段应使用相同的角度分界。另用 `--next-run` 测试一组更晚、同装配、同标定、同背景姿态的完整往返。预测只使用第一组数据建模。优先查看 `sweep.motor_current_A.next_run` 中的 RMSE 和绝对误差 P95。该对照只表明方向项的预测价值，不能分解摩擦、弹性与控制器作用。
- `interaction` 再加入方向符号乘 sin(q) 和 cos(q)，允许两个方向的曲线形状不同。若某个训练分组不足以确定 6 项，则跳过这一模型。`interaction_screen` 比较六项与四项，检查后续分箱 RMSE 降幅至少 20%、P95 下降、分段交叉验证 RMSE 下降，以及正负角各两种方向的 RMSE 全部下降。筛选规则来自对已有数据的探索，需另采一轮核验。`hold_pairs` 和 `next_hold_pairs` 单独比较同目标、相反方向接近后的静止窗口，`odd_A` 是增角与减角到达后的电流中位数之差的一半。
- `sweep.paired_motion` 在 2° 网格上对齐两轮各自的增角和减角名义关节力矩。每轮计算双向均值和半差（增角减去减角后除以二），分别比较两轮的 RMS 差。仅接受同方向唯一运动段内的实测分箱或间隔不超过 3° 的线性插值，段内角度重复时跳过该段。只有两轮四条轨迹均连续覆盖的相邻网格才参与积分，范围见 `intervals_deg`。逐段用梯形法对半差按弧度积分，除以覆盖弧长得到 `mean_half_difference_Nm`，积分乘二得到 `nominal_loop_work_J`。孤立点只参与点比较。这里使用电流中位数、名义力矩系数和理想绳路投影，不能据此确定绝对关节力矩或摩擦耗能。
- 六项模型可用时，`next_run.local_with_fallback` 以同样的插值规则查询第一轮同方向的角度分箱。无唯一支持时用六项预测，计入 `fallback_bins`。电流和名义力矩分别对后续全部入选分箱评分。`local_screen` 相对六项模型检查 RMSE 降幅至少 20%、绝对误差 P95 下降、正负角及两个方向四组的 RMSE 均下降。筛选只适用于低速、同背景复测，仍需新一轮数据验证。
- 若验收时同步统计原始帧，可按关节号字符串提供 `fixed_current_models`（can、angle 和 direction 两套系数）以及 `raw_current_scores`（两套模型各含 frames、rmse_A、p95_A 和 bias_A）。程序核对通道、系数和入选区间帧数，列为 `recorded_frame_scores`。每帧使用反馈角、方向及当帧电流，误差为预测减反馈。分箱中位数无法重建逐帧误差。
- 单独使用 `--historical-j1 raw.csv` 可复算旧装配、指定速度 20°/s 的 J1 扫描，需同目录 `run.json`。仅取 J2 为 90°、J1 在 [15°,135°) 的第 5～8 段。前两段训练，后两段检验。此对照与脱索实验分开。
- `design` 输出离线候选点。预先指定 4 对镜像验证点，再从独立候选中按信息矩阵行列式增益选取 16 个训练点。验证点含一对内部姿态，另三对覆盖正负两侧。J1 固定时，J2 至 J6 的目标最大绝对值依次为 54°、56°、46°、41°、56°，连同双向接近点为 60°、60°、50°、45°、60°。J1 复原后其目标和接近范围分别为 ±56° 和 ±60°。只核对 URDF 包围盒、SRDF 排除项与每个点附近的局部接近段。未核对点间路径、真实绳路或环境。它不提供可执行轨迹，单关节可达不保证组合可达。

## 从上一停靠点预测下一点

`holding` 使用两组时间不重叠的静态记录，对 J2～J6 的单轴运动分别分析。拟合输入为目标总角和最后一段的方向，输出是停稳后的 CAN2～CAN6 电流。按角度、加入方向、再加入方向与角度的乘积三种模型比较。仅用训练文件估计参数。检查 `later_session` 和 `same_background` 是否均为真。若测试记录更早或其他轴的角度不同，分开解释为历史复算或跨姿态检验。

- `all_test` 使用全部可比终点。`one_step` 只评估相邻两步都沿同一关节运动且停靠窗口都合格的终点。不跨缺测、换轴和会话分段。无连续点时不输出此项。
- `active_can` 按绳路导数确定这段需要转动的电机。`previous` 直接沿用上一点的电流，`frozen` 仅按角度和方向预测，`passive_previous` 对理论上不转的电机沿用上一点。`residual` 将上一点实测与预测之差叠加到本次预测，`passive_residual` 只对理论上不转的电机叠加。所有方案用同一批终点评分。
- `active_rmse_A` 只汇总需要转动的电机。`combined_rmse_Nm` 在所有入选终点和 J2～J6 上等权计算，使用目标姿态下的理想绳路和名义输出轴力矩系数。各轴分数见 `ideal_cable_Nm`。二者的单位和汇总范围不同。
- `train_pairs`、`test_pairs` 按相同目标配对。分别取两侧接近后各通道的电流中位数再投影，给出均值与半差（增角减去减角后除以二）。共同偏置、摩擦和绳路误差仍可能存在。不能据此直接确定重力、回差角或实际末端偏差。

## 动力学

`transient` 复算 100 Hz 空载实验的完整单轴运动段。需要同目录下的 `run.json`，并显式指定当时的装配。选取背景姿态一致的段，训练与验证按完整步号隔开，两边均需有正反向运动。上例使用旧 J1 实验，J2 当时为 90°。同一记录的 J2 转场可用 `--joint 2 --train 1 4 9 12 --test 2 3 10 11`。步号只对应这次记录。先看 `in_train_range_windows`，它统计有多少个验证窗口的中心角落在同方向某个训练段的实际角度范围内。区间外结果属于外推。

以 5 帧中至少 3 帧沿目标方向速度大于 0.75°/s 选取运动中心。分别在 8、12、16 个采样间隔内按真实时间用梯形积分平均电流、名义力矩及各回归项。加速度取窗口两端反馈速度之差除以时长。每段单独处理，首尾各 150 ms 单列为 `edges`。先拟合方向随角度变化的六项模型，再依次加入角速度 `velocity_rad_s` 和角加速度 `acceleration_rad_s2`。各窗口重叠，不能视为独立试验次数。

初筛检查三个窗宽的名义惯量系数均为正且最大值不超过最小值的 1.25 倍，各窗宽的起停 RMSE 至少降低 10%，全程 RMSE 和绝对误差 P95 均不变差。`response_shift_frames_at_12` 仅在每段内将响应相对输入移动 −2、0、+2 帧，正数取更晚的响应，三组均裁去两端各两帧。用于核对符号敏感性，不用验证集选择延迟。即使通过，也需跨速度、跨轨迹复测，不能直接用作惯量补偿。

`quasistatic` 用同一装配下的五组低速数据联合辨识。按 J2 至 J6 顺序给出训练和后续验证文件，同一个文件含多轴分段时可重复指定。每行只预测正在扫描的那个关节，固定其他轴为该段的背景目标角。使用 9 组质量和一阶质量矩（每组 4 列）、5 个协议常偏和 5 个方向系数。常偏按传动雅可比对应列和电机方向投影，方向项按该列绝对值乘关节运动符号投影。比较加方向项前后的预测误差，单位为名义理想绳路下的 N·m。按归一化后最大奇异值的 0.0001 截断。这里不辨识惯量，单轴单速度的数据也不能单独确定库仑摩擦。输入信号为控制器角度与电机电流，尚需独立关节角与力矩测量检验物理量。

固定基座、无外部接触。只取 URDF 几何，用九个运动连杆各自的质量、一阶质量矩、关于连杆原点的惯量六分量构造 90 列回归矩阵。不使用 CAD 惯性数据。工具块可单独计算，工具不变时并入末端。用 A 表示模型输出轴角对总关节角的雅可比，D 为协议方向矩阵。协议输出轴力矩 m 用 Iq 码乘 `amps_per_count` 和 `nm_per_amp` 得到，系数已包含减速比。理想绳路投影为 `A.T @ (D * m)`，只用于估算。J2 预测启用时忽略其历史相关导数，静态编码器一致性检查也跳过 CAN2。

`dynamics` 将刚体回归矩阵变换到 CAN 顺序，比较刚体加常偏与再加入各输出轴惯量、黏性和库仑项的模型。按训练集列尺度归一化后进行截断奇异值分解。输出系数用于预测，秩不足时不能解释成唯一的物理参数。检查保留秩、条件数、验证集误差和 `unsupported`（验证行落在训练所保留子空间外的最大相对分量）。

输入见 [synthetic_dynamics](validation.py)。实测时将 `source` 设为 `measured`，按轨迹 ID 指定整条留出的 `holdout`。每条轨迹需 `id, calibration, setup, quality, time_s, q_rad, dq_rad_s, ddq_rad_s2, iq_raw`，质量为 `ok`。按同一时钟对齐，速度使用电机反馈换算，需先在各自轨迹内处理噪声、时延和加速度，避免跨训练与验证边界。输入为连续时间和对应的 N×6 数组。仅有静态中位数或匀速分箱时不做惯量辨识。

## 独立测量

- `wrist` 接受 `source=external`、`motor`（4 或 5）、`before_deg` 和 `after_deg`（每行是独立测得的 J2 和对应腕关节有符号总角）、`protocol_delta_deg`（原始协议角增量）、分组 `groups` 和留出组 `holdout`。优先固定 J2，比较弦长系数对留出绳长增量的预测。控制器角来自同一套绳路反解，不能用于外部核验。
- `endpoint` 输入见 [synthetic_tracker](validation.py)，实测用 `source=tracker`。将事先独立配准到 `base_link` 的靶心 `marker_base_mm` 与目标角 `target_deg` 配对。提供靶心在 tool0 下的已知偏置 `marker_tool0_mm`。靶心在末轴轴线上时单点位置无法观测 J6。相同姿态的重复测量整组留出。可选的六轴 `predicted_load_nm` 需在运动前可得。比较关节常偏、常偏加负载项的留出位置误差。回放假定小修正附近的误差保持不变，实际改善要用新的外部测量复核。
- 轴上单靶且 J1 固定时，可在顶层设 `"fit_joints": [2,3,4,5]`。复原后可加入 1。省略时拟合所有可动关节，秩不足时不做回放。若每条样本提供末段起点 `approach_from_deg`，要求同一 `pose_id`、同一目标、各轴接近方向相反的样本成对出现。`approach_separation` 直接统计两组实测靶心均值之间的距离。另用接近方向符号拟合关节偏差，分别比较有无负载项的结果。参数按常偏、可选负载、可选方向分块，每块按 `fit_joints` 排列。修正导致接近方向改变时，方向模型跳过该组回放。
- `--verify` 运行人工生成的回归、秩和跟踪仪算例。用同一模型合成并拟合只检查数值实现。另有点质量加速度差分、虚功和靶点雅可比单测。程序不会把合成数据或离线回放标记为实机验证通过。

## 末端精度实测对照

`accuracy` 单独比较补偿前后两次实际测量，不重拟合模型，不平移或旋转误差。输入结构见 [paired_fixture](test_measurements.py)。所有样本使用同一配准、装配、标定、负载和靶心。每次重复都要重新接近目标，不能把一次停靠时的连续采样当作多次重复。

1. 顶层记录 `source`（实测用 `tracker`）、`frame`（`base_link`）、`setup`、`registration`、`calibration`、`frozen_model`、`marker_tool0_mm`。给出事先选定的训练和验证关节角数组 `train_deg` 与 `test_deg`。保留配准和冻结模型的原始记录，便于核对。
2. `poses` 每个验证目标一项，含 `target_deg`、事先指定的三维靶心目标 `target_base_mm` 与 `pairs`。每对记录相同的接近起点 `approach_from_deg`。补偿前关节指令为目标角，补偿后为 `corrected_deg`。两次必须保持相同的接近方向。
3. 每对的 `before` 和 `after` 分别含唯一读数标识 `reading_id` 及实测坐标 `marker_base_mm`。每个目标有两个相反的接近方向，两侧重复数相同，各点次数相同。漏点、重复使用标识或混入训练目标会拒绝计算。

位置误差的均方等于三项之和，分别是每点平均靶心偏差的均方、两方向平均靶心间距均方的四分之一、同方向重复测量相对组均值的均方。对应 `centroid`、`approach_separation`、`within_direction`。均按三维欧氏距离统计，单位 mm。每点 RMS 按 `test_deg` 顺序列出。

本研究暂定至少 8 个完整留出目标，每个方向至少 3 次。补偿后总体 RMS 至少降低 20%，绝对距离 P95 和双向间距 RMS 均不得上升。检查单点和同向波动，避免总体改善掩盖局部问题。合成数据始终返回 `measured_criteria_met=false`。软件只校验所给记录与数值条件，现场独立测量和配准质量须另行核对。
