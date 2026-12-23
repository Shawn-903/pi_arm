# 程序执行与控制会话

## 用途与运行条件

网页、步骤程序和 Python SDK 共用 manager 的运动准入与到位核验。`pi_arm_execution` 管理程序、独占控制会话、暂停停止和运行记录；正常 `bringup.launch.py` 自动启动该节点。机械臂须已使能、反馈新鲜、模型与硬件控制条件有效。

连接客户端即可查询状态。程序启动或 SDK 进入 `control()` 后取得控制权；运动、等待和暂停期间，其他客户端不能插入运动。每 500 ms 续租，manager 默认在 3 s 未收到续租后撤销令牌并发起停止。SDK 另有连接心跳；程序的续租由树莓派负责。

| 操作 | 结果 |
| --- | --- |
| 暂停运动 | 当前步骤完成到位核验后暂停 |
| 暂停等待 | 暂停计时，保留剩余时间 |
| 继续 | 核对控制器、反馈和令牌后继续 |
| 停止 | 先禁止下一步，取消当前运动并请求保持当前位置 |
| 停止失败 | 保存原因和未确认状态，结束本次运行，不再派发 |

停止时，执行服务收到硬件应答后，用新采集的六轴反馈确认静止。电机已全部失能时保持失能。某台电机未确认保持时，网页和 SDK 显示其 CAN ID 和原因；位置偏差按电机协议角显示。

停止后不能继续原运行。SDK 异常退出、断线或心跳超时会停止并结束会话。网页关闭、刷新或断线不影响已启动的步骤程序。执行服务或 manager 重启后，旧运行不能自动续跑；重连后重新创建控制会话。

## 到位和等待

运动完成要求六个关节到位并停稳，硬件确认保持后再用一帧新反馈复核。到位、等待和下一次手动步进共用连续的停稳记录。释放控制权时只交接已验证的记录，下一次运动仍须重新取得控制权。电机运动标志用于诊断，允许范围内的小幅波动和短暂速度脉冲可以通过核验。具体参数见[到位与保持](../src/pi_arm_manager/README.md#到位与保持)。

`wait` 和 `arm.wait()` 按指定时长计时。暂停会冻结计时。偶尔出现的运动标志不会重置计时，时间到后要等控制器就绪才能继续。执行服务会核对控制器实例、本次任务编号和到位结果。

等待、暂停和脚本两次调用之间，控制器逐帧检查保持状态。若位置变化超限、持续漂移、未通过停稳核验的运动标志持续一个窗口或反馈失效，后续运动会被拒绝。步进使用同一帧的 `READY` 与成功到位记录，保留原始运动标志供诊断。首次准入和停止确认仍核对原始反馈。查看网页的运行记录或 SDK 的 `get_state()["hold_error"]` 可排查原因。到位超时和保持异常的逐帧数据保存在 manager 的 ROS 日志中，搜索 `settling_window` 即可查看。

如果网页显示“停止未确认”，请暂停操作、让人员远离运动和坠落范围。控制器禁止新运动。检查现场支撑和设备状态后再处理故障。停止确认和运行记录可用于排查，电机仍使能时也可能失去位置保持。

## 网页 Python 脚本

在「在线编程」切换到「Python 脚本」。可打开保存到当前控制器的脚本，也可导入或导出 UTF-8 的 `.py` 文件。步骤编程和 Python 分开显示，共用程序名称和版本检查。输入 `arm.` 后用方向键选择，Tab 补全。Ctrl + S 保存，Ctrl + Enter 检查并预览。

```python
step = 2
n = 5
for i in range(3):
    print("轮次", i + 1)
    arm.sweep(joint=1, step=step, count=n, speed=2, dwell=1)
```

每次调用 `sweep` 取一次当前起点。上例每轮相对起点依次到达 2°、4°、6°、8°、10°、8°、6°、4°、2°、0°。若要求多轮共用同一起点，可直接调用一次 `arm.sweep(1, step=2, count=5, cycles=3, dwell=1)`。

| 接口 | 含义 |
| --- | --- |
| `arm.move_relative(joint, delta, speed=2)` | 按执行到该步时的实测关节角增量运动，单位为度 |
| `arm.move_absolute(joint, angle, speed=2)` | 给一个关节设置绝对目标角 |
| `arm.sweep(joint, step, count, speed=2, dwell=0, cycles=1)` | 有符号步长、单程步数、速度、每步停留秒数和往返轮数 |
| `arm.movej(target, speed=2, acc=5)` | 六个关节角组成列表，按 °/s 和 °/s² 设置速度和加速度 |
| `arm.wait(seconds)` | 等待指定秒数 |
| `arm.angle(joint)` | 读取 J1–J6 的角度，J3、J4、J5 用复合关节总角 |
| `arm.current(can)`、`arm.torque(can)` | 按 CAN ID 1–6 读取反馈电流 A 和估算电机输出轴力矩 N·m。后者由电流乘以电机系数得到，不能当作关节力矩。编号作为位置参数传入 |
| `print("角度", arm.angle(1))` | 写入运行日志，网页显示最近 20 条，运行记录保存完整输出与对应源码行 |

四类运动均支持可选参数 `output_limit`（输出轴限速 °/s）。控制器在执行前和实际派发时校验目标。检查和模拟只调用 `program_validate`，按预期到位角推算后续角度，电流及力矩取预览快照。模拟按步骤回放，可拖动进度条，不模拟动力学、碰撞或真实耗时。只有「启动脚本」才会提交 `program_start`。正式运行冻结源码，按执行时反馈计算分支，实际路径和步数可能与预览不同。暂停、继续、停止以及断线行为沿用步骤程序。网页关闭后程序仍会执行。

脚本存档使用 schema 2，`kind` 为 `python`，`source` 为源码，`steps` 为空数组。服务端按白名单解释 Python 语法树。支持数字、布尔值、短文本、六轴目标、变量、算术、比较、布尔运算、if / elif / else、for / range、顶层 def、return、abs、min、max、round。禁止导入模块、文件与网络操作、任意属性访问、递归和无限循环。每个脚本最多 16384 字符、1500 个语法节点、20000 次语句和表达式求值、2000 个展开步骤（含等待和输出）、100 条日志，每条 256 字符。

## 程序参数

程序采用 JSON schema 2，包含 `name` 和 `steps`。关节角与姿态使用度，末端位置使用毫米，时间使用秒。支持整组运动、单关节指令、`wait` 和单层 `repeat`。展开后最多 10000 步，含往返和停留。

```json
{
  "schema_version": 2,
  "name": "点位往返",
  "steps": [
    {"type": "repeat", "count": 3, "steps": [
      {"type": "movej", "point_id": "点位A的ID", "params": {"vel": 2, "acc": 5}},
      {"type": "wait", "seconds": 1},
      {"type": "movej", "point_id": "点位B的ID", "params": {"vel": 2, "acc": 5}}
    ]}
  ]
}
```

J3、J4、J5 的关节目标和反馈使用两级总角。读入第 1 版程序时自动换算运动目标和点位快照，保留笛卡尔位姿、点位 ID 及原运行记录。新运行记录带有 joint_angle_convention 字段，值为 total。

下表中的整组运动可引用 `point_id` 或在 `params` 中直接给目标。

| 运动 | 参数 |
| --- | --- |
| `move` | `targets` 六关节角；`max_speed` 度/秒 |
| `movej` | `target` 六关节角；`vel` 度/秒；`acc` 度/秒² |
| `movel` | `target=[x,y,z,rx,ry,rz]`；`linear_vel` 毫米/秒；`linear_acc` 毫米/秒²；`angular_vel` 度/秒；`angular_acc` 度/秒² |

`output_speed_limit` 为输出轴限速，范围 1/6–20 度/秒。关节速度和输出轴限速默认均为 20 度/秒。关节和末端角速度上限为 20 度/秒，直线速度上限为 200 毫米/秒。笛卡尔点位和步进未指定速度时使用 20 毫米/秒和 4 度/秒。MoveL 旋转加速度由后端规划配置决定，`angular_acc` 不构成独立约束。引用关节点位时支持 `move` / `movej`，笛卡尔点位使用 `movel`。

点位可跨模型和标定版本使用。程序和 SDK 按点位保存的关节角或末端位姿生成目标，使用当前模型执行。运行模式、单位、坐标系和关节顺序须匹配。点位快照保留保存时的模型和标定 ID，A/B 采样记录使用采样时的模型和标定 ID。

启动时冻结完整步骤、点位值和参数。运行中编辑原点位或原程序只影响下次启动。失败、取消、停止未确认均不会进入下一步。

### 单关节程序指令

三种指令直接在 `params` 中填写 `joint_id`（整数 1～6）及下表字段，不引用点位。可选的 `max_speed` 默认 2°/s，`output_speed_limit` 默认 20°/s。单关节运动走现有位置控制接口，J3～J5 使用两级总角。

| 类型 | 指令参数 |
| --- | --- |
| `joint_absolute` | `target_angle` 为目标关节角。 |
| `joint_relative` | `delta` 为非零增量，每次从该步开始时的实测关节角计算目标。 |
| `joint_sweep` | `delta` 为非零有符号步长，`count` 为单程步数，`cycles` 为往返轮数（默认 1），`dwell_s` 为每步到位后的停留秒数（默认 0）。步数和轮数均为正整数。 |

```json
{
  "schema_version": 2,
  "name": "等间距往返示例",
  "steps": [
    {"type": "joint_sweep", "params": {"joint_id": 1, "delta": 2, "count": 5, "cycles": 1, "dwell_s": 1, "max_speed": 2}}
  ]
}
```

每次进入往返指令，树莓派在上一动作到位后取一次实测起点 q₀，先检查起点和折返点。每轮按 k = 1…N、N−1…0 依次下发 q₀ + k × delta，所有轮次共用 q₀。停留大于 0 时每次运动后展开一个等待步骤。外层循环再次进入往返指令时重新取起点。

校验和启动时按可用反馈及前序目标预检限位。`preview_deg` 表示预计目标。MoveL 后或缺少有效反馈时，未知起点留到执行时核对。运行记录的 `request_params` 保留输入及适用的 `origin_deg`，`params.target_angle` 记录实际提交的目标。预检不下发运动。

## WebSocket 调用

关节步进只提交选中关节的目标角。控制器从当前反馈取得其余关节角，每个轨迹周期用六个关节角统一换算各电机的位置，实现绳索联动补偿。单关节定位使用同一流程。反馈有效时，未选中关节越过指令限位最多 0.5°（含）可取该边界作为保持目标，超过 0.5° 则拒绝本次运动。选中关节的目标须在限位内。

地址为 `ws://树莓派IP:8765`。每次请求使用不同 `msg_id`；会产生运行或运动的请求另带稳定的 `request_id`，重查同一请求时使用原编号。

```json
{"type":"req","msg_id":1,"cmd":"session_open","params":{"name":"Python 控制","request_id":"客户端生成的UUID"}}
```

响应为 `{"type":"rsp","msg_id":1,"code":0,"ms":"ok","data":{...}}`，后台还会推送 `type=state`。`code=0` 表示请求被处理；运动成功以步骤的 `SUCCEEDED` 终态为准。

| 命令 | 参数 / 返回 |
| --- | --- |
| `get_info`、`get_state` | 控制器版本 `version`、协议版本 `protocol_version`、模式、能力、模型元数据 / 新鲜反馈和当前执行状态 |
| `session_open` | `name`、`request_id`；返回 `session_id`、`run_id`、控制器实例 |
| `session_heartbeat`、`session_close` | `session_id`；必须由创建会话的连接调用 |
| `move`、`movej`、`movel`、`wait` | 运动参数或 `seconds`，加 `session_id`、`request_id`；返回步骤编号 |
| `step_move` | `space=joint/position/orientation`、从零开始的 `axis`、`delta`、`request_id`；可附 `session_id` |
| `move_to_point` | `point` 为名称或 ID，`motion=move/movej/movel` 及速度参数、`request_id` |
| `task_get` | `step_id`；查询持久化步骤状态和 `task_id` |
| `task_cancel` | 运行编号 `run_id` 和步骤编号 `step_id`。取消当前步骤会停止所属会话，已结束的步骤返回原结果。 |
| `request_get` | `request_id`；返回 `accepted`，尚无受理记录时为 null |
| `execution_state` | 查询当前/最近一次运行 |
| `execution_pause/resume/stop` | 可附 `session_id` 或 `run_id` 核对目标运行；网页可控制当前运行 |
| `program_list/get/save/delete` | 列表、按 `id` 读取、`program`+`revision` 保存、按 `id`+`revision` 删除 |
| `program_validate` | `program`；返回展开步数和冻结目标 |
| `program_start` | `id` 或 `program`，以及 `request_id` |
| `run_list/get/export` | `limit` / `run_id` / `run_id`+`format=json/csv` |

旧式单次运动调用仍可使用。带 `request_id` 的单次运动进入执行服务，生成运行记录并去重；不带编号的兼容调用直接转给 manager，仍受最终控制权检查。相同编号、相同内容只受理一次；编号被用于不同内容时拒绝。停止和心跳独立处理，不等待普通请求完成。

## 返回结果与异常

`run_id` 标识一次程序或控制会话，`step_id` 标识其中一次调用，`task_id` 是 manager 的运动任务号。状态同时携带 `controller_instance_id`，不能只凭重启前的任务号判断新任务。运动受理先返回步骤编号，随后可查询到任务号。

运行状态包括 `STARTING`、`RUNNING`、`PAUSING`、`PAUSED`、`STOPPING`、`SUCCEEDED`、`CANCELED`、`FAILED`、`INTERRUPTED`。SDK 的 `MotionResult` 仅用于成功到位；其他终态抛出带编号、错误码和原因的 `ArmError`。

| 错误码 | 含义 |
| --- | --- |
| 1004 | 参数、版本或请求编号冲突 |
| 2001 | 状态/服务不可用 |
| 2003 | 控制权或运动被占用 |
| 3006 | 停止或位置保持未确认 |
| 3101 | 会话无效、已结束或令牌失效 |
| 3102 | SDK 连接或心跳丢失 |
| 3103 | 已暂停，暂不受理新步骤 |
| 3104 | 控制器/执行服务重启或任务反馈无法核对 |
| 3105 | 关键运行记录无法写入 |
| 3106 | 运动未成功结束 |
| 3107 | 客户端等待超时，已请求停止 |

manager 的具体规划、硬件和到位错误码会原样保留。请求超时先查 `request_get`，不要自动重发运动。运动等待超时应请求停止并检查 `stop_confirmed`；失败时保留运行记录和现场反馈以便排查。

## 实机运行记录保留与恢复

[历史维护工具](../scripts/maintain_history.py) 只处理指定目录下已有的 `execution-real.sqlite3`，不连接 ROS、网页或 CAN。网页默认读取最近 100 条，`run_list` 每次最多返回 500 条，按日期和结果筛选只在已取回的列表内进行。可按已知运行编号请求 `run_get` 或 `run_export`。显示条数和保留天数分别计算。

| 已结束的实机记录 | 自动清理时间 |
| --- | --- |
| 手动单次运动、有限步进成功 | 结束超过 7 天 |
| 手动失败、取消、中断 | 结束超过 30 天 |
| 普通 SDK 会话、在线步骤程序、网页 Python 程序 | 结束超过 90 天，含失败、取消和中断 |
| A/B 重复定位、实验和标定证据、指定保留的运行、停止未确认记录 | 长期保留，排查完成后另行处置 |

按树莓派 UTC 时间与有时区的 `finished_at` 之差计算，刚到期限仍保留。时间缺失、倒置或没有时区的记录保留。时间不准时先核对设备时钟。下列保护优先于期限。

- A/B 程序及带采样标记的运行、错误码 3006、停止事件未确认、失败或取消且明确标记停止未确认的运行自动保留。旧记录还按名称识别精度、测量、动捕、标定、方向复核、回差、POE 等实验，具体词表见脚本 `EXPERIMENT`。名称无法表达实验用途时，请显式标记。
- 新实验在程序或 SDK 会话名称中加入 `[keep]` 或“长期保留”。已有运行在数据目录 `history-keep.txt` 中每行写一个完整 `run_id`，可在 `#` 后写备注。修改已保存的程序名不改变历史快照。删除名单条目前核对归档，下一轮会重新按期限判断。
- 保留已保存程序、请求受理结果和指纹。旧请求重试仍按原编号去重，历史到期后相应的运行和步骤详情不再可查。点位、当前零点、绳索配置、原始标定文件、测量数据和模拟库均不参与过期删除。

### 预览与执行

在树莓派仓库根目录运行。工具需要 Python 3.11 或更高版本，默认目录是 `~/.local/share/pi_arm`。改过数据目录时加 `--data-dir` 并同步更新定时任务。自定义数据库文件名不会被默认任务清理。

```bash
python3 -B scripts/maintain_history.py
python3 -B scripts/maintain_history.py --apply
```

第一条只统计，第二条会在有过期记录时执行。部署时可改用 `python3 -B scripts/maintain_history.py --release V0.73 --apply`，替换为本次版本号。部署模式即使没有过期记录也会备份实机库与现场文件。

工具通过 SQLite 在线备份接口取得完整数据库，核验数据库完整性与 SHA-256 后，才允许在单个事务内清理运行、步骤、程序快照与关联事件。备份失败不会执行删除，事务失败回滚。存在未结束的任务或步骤时返回 `busy`。备份期间如数据库有其他写入或保留名单变化，返回 `changed`。两种情况均不删记录，退出码 75，定时任务下次再试。SQLite 释放的页由后续写入复用，不在线执行 `VACUUM`。

### 每日自动维护

树莓派默认工作区为 `~/pi_arm`。由执行服务所属用户安装下列两个独立的 systemd 用户单元。首次安装前检查同名文件，升级时对比本地自定义设置。安装不用重启控制服务。

```bash
mkdir -p ~/.config/systemd/user
cp -n scripts/systemd/pi-arm-history.{service,timer} ~/.config/systemd/user/
systemctl --user daemon-reload
systemctl --user enable --now pi-arm-history.timer
systemctl --user list-timers pi-arm-history.timer
journalctl --user -u pi-arm-history.service -n 10
```

用户管理器运行时每天本地时间 04:15 触发，错过的计划在用户管理器下次启动时补跑。暂停自动维护用 `systemctl --user disable --now pi-arm-history.timer`。普通维护不要求管理员权限。

### 备份轮换与恢复

- 备份位于数据目录的 `backups/history/`。每次成功维护后，同类自动备份保留最近 3 份，部署备份保留最近 3 个版本各自最新一份。部署副本还包括 `points-real.json`、首改备份、软件零点、`kinematics/` 和 `calibration/`。在重要备份目录创建 `KEEP` 文件可将其移出轮换。既有手工备份、含额外文件、缺少本工具清单或校验不一致的目录均不自动删除。
- 先在独立目录恢复并核对 `manifest.json` 各文件的 SHA-256，检查数据库 `PRAGMA integrity_check` 返回 `ok`。仅查阅旧运行时使用副本，避免覆盖新记录。
- 如确需整库回退，先暂停定时器，确认机械臂已妥善支撑、无活动任务，停止控制服务并备份现状。确保旧库已关闭，将当前数据库及同名 `-wal`、`-shm` 一并移至独立备份目录，再放入已验证的数据库副本。回退会同时回退程序和请求去重记录。恢复现场参考需要单独核对实物、零点与模型。恢复后先只读核验，再启用定时器。

## 数据与部署

默认记录为 `~/.local/share/pi_arm/execution-real.sqlite3` 和 `execution-mock.sqlite3`，通过 `execution_file` 参数改路径。SQLite 使用事务、WAL 和完整同步；运行快照、步骤终态、停止结果在树莓派持久保存。关键记录写入失败会禁止后续派发并请求停止。耗时用单调时钟，记录日期用 UTC。

点库继续使用 schema 1。首次修改既有点库前保留 `.v0.5.bak`；导出使用原始精度。名称/备注修改保留点位 ID 和来源，数值修改记录为手动来源；导入保留 ID 及原来源信息，并记录导入来源。先预检，再以同一库 revision 整批提交，冲突可跳过或更新相同 ID。

本次 ROS Action 增加 `control_token`，RobotState 增加控制器实例标识，并新增 `ControlSession`、`ExecutionCommand`、`ExecutionState`。升级时停止旧服务、统一重建相关包，再启动同一套 install；不要混用新旧生成接口。

ROS 客户端可通过 `/pi_arm/execution/command` 调用以上命令：`command`、JSON 字符串 `params_json`、客户端自选的稳定 `connection_id`；SDK 会话需续发心跳。`/pi_arm/execution/state` 发布当前运行。直接使用 manager 时，通过 `/pi_arm/control_session` acquire/renew/release 获得令牌，并把令牌放入运动 Goal。`StopMotion` 会撤销当前令牌。

Python 安装与完整调用示例见 [SDK](../sdk/python/README.md)。实现验证和实机待验项见 [版本记录](versioning.md)。
