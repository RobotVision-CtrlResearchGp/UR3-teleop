# UR3 + Geomagic Touch 遥操作（`teleop_v2`）说明

> **2.3.1本地代码发布**：参数输入窗口、单/双相机、本地桌面预览、实时后端、联合导出见
> [RELEASE_GUIDE.md](RELEASE_GUIDE.md) / [BACKEND_API.md](BACKEND_API.md)。
> 本版尚未做实体联调，下面2.0现场记录不代替2.3验收；浏览器操作页面暂未开发。

> **当前状态**：v2.0 为正式版。`--mode hardware` 已在真实 UR3 CB3 + Touch + Robotiq 2F-85 + RealSense 上完成现场验证并投入使用（`g yes` 准备点、鼠标式变速缩放、边界切向滑行、`hold_force` 夹爪均已使用）。**现场操作、参数、故障排查见 [TELEOP_V2_OPERATIONS.md](TELEOP_V2_OPERATIONS.md)**。下文 1–5 节的架构、公式与安全边界仍然有效；但其中“硬件入口默认禁用”“灰白键尚未接入实体夹爪”“默认 0.1 rad/s”等表述已过期（硬件入口已启用，灰白键由 `hold_force` 接入，速度以命令行参数为准、上限 1.5 rad/s）。换机/换夹爪/重装 Touch 后须重新核验标定。

---

## 1. 模块结构

所有新增代码与资产均隔离在 `teleop_v2/`、`tests_v2/`、`teleop_v2.py` 与本文档中，不修改既有控制脚本、驱动、配置或已采集数据：

| 文件 / 目录 | 职责说明 |
|---|---|
| [teleop_v2/config.py](teleop_v2/config.py) | 控制参数（`ControlConfig`）、映射参数（`MappingConfig`）、显式 TCP 偏置（`TcpOffset`）及结构化校准清单（`CalibrationManifest`，防单布尔值绕过名义模型校验）。 |
| [teleop_v2/transforms.py](teleop_v2/transforms.py) | 严格校验的 SO(3)/SE(3) 变换库（`PoseSE3`、四元数 `xyzw` 双覆盖符号不变、`0` 与 $\pi$ 附近稳定的对数/指数映射、单位转换与 `frame_id` 归一化）。 |
| [teleop_v2/mapping.py](teleop_v2/mapping.py) | 耦合 6D 相对位姿映射器（`RelativePose6DMapper`，支持独立姿态锁与离合重锚无跳变）以及可选相对关节映射器（`RelativeJointMapper`，无人工相对角度限位、跨 $\pm\pi$ 连续展开）。 |
| [teleop_v2/kinematics.py](teleop_v2/kinematics.py) | 解析名义 URDF（`teleop_v2/assets/ur3_nominal.urdf`）的运动学链（显式处理 `base_link` 与 `base` 绕 Z 的 $\pi$ 差异与 `TcpOffset`）、解析几何雅可比与有界阻尼最小二乘 6D 联合 IK（`UR3Kinematics`，保留连续第 6 轴无 $2\pi$ 跳变，显式区分不可达/奇异/关节限位/不收敛）。 |
| [teleop_v2/mailbox.py](teleop_v2/mailbox.py) | 线程安全最新值邮箱（`LatestMailbox`），记录源时间戳、接收单调时钟与序号；拒绝非有限值、重复帧与倒序帧且不刷新接收时间；支持回归锁存故障。 |
| [teleop_v2/trajectory.py](teleop_v2/trajectory.py) | Ruckig 6 自由度加加速度受限轨迹规划器（`SmoothTrajectoryPlanner`，区分 `plan_candidate` 与 `commit`）及无超时补发突发的固定周期节拍器（`FixedRatePacer`）。 |
| [teleop_v2/control_core.py](teleop_v2/control_core.py) | 不依赖 ROS/硬件的解耦 IK 工作线程（`IKGoalWorker`）与单拥有者串行化控制核心（`TeleopControlCore`），实现 `PAUSED`/`ARMED`/`FAULT` 状态机、无自动恢复、暂停/故障与 `send_servo_j` 互斥串行化。 |
| [teleop_v2/io_workers.py](teleop_v2/io_workers.py) | 后台 I/O 拆分：USB 夹爪唯一后台拥有者（`GripperWorker`，最新命令槽合并、不自动激活、不重试写动作）、灰白键夹爪策略（`GripperButtonPolicy`）、相机后台采样（`CameraHub`）、有界异步录制线程（`AsyncRecorder`，伺服路径仅 `put_nowait`，满队列/崩溃即锁存故障）。 |
| [teleop_v2/backends.py](teleop_v2/backends.py) | 离线假后端（`FakeArmBackend`、`FakeGripperBackend`、`FakeCameraBackend`）、只读 shadow 空槽后端（`ShadowSinkBackend`）、只读 ROS 2 shadow 适配器（`ReadOnlyRosShadowAdapter`，延迟导入 `rclpy`）、既有夹爪/相机懒加载适配层，以及受门禁保护的 CB3 PolyScope 3.15 RTDE 适配层（`RtdeArmBackend`，离线永不导入或连接）。 |
| [teleop_v2/runner.py](teleop_v2/runner.py) | 离线端到端示例、只读 ROS shadow 入口与真机 CLI 门禁拒止逻辑。 |
| [teleop_v2/assets/](teleop_v2/assets/) | 复制自 `.runtime/sim/ur3.urdf` 的名义模型 `ur3_nominal.urdf` 与来源声明 `PROVENANCE.json`（明确标注 `calibrated: false`）。 |
| [teleop_v2.py](teleop_v2.py) | 命令行入口，默认 `--mode offline`。 |
| [tests_v2/](tests_v2/) | 无硬件/无 ROS 离线单元与集成测试套件。 |

---

## 2. 默认模式与运行命令

使用已备齐 `numpy` / `scipy` / `ruckig` 的虚拟环境 `/home/jj/projects/robotics-codex/.venv/bin/python` 运行，**不会连接任何真机、串口、相机或 ROS 节点**：

```bash
cd /home/jj/projects/UR3-teleop

# 1. 默认模式（offline，6D 耦合位姿模式，假后端 + 慢 USB / 慢写盘隔离演示）
/home/jj/projects/robotics-codex/.venv/bin/python teleop_v2.py

# 2. 离线模式测试可选相对关节映射
/home/jj/projects/robotics-codex/.venv/bin/python teleop_v2.py --target-mode relative_joint --duration-s 1.0

# 3. 运行全部离线单元与集成测试
/home/jj/projects/robotics-codex/.venv/bin/python -m unittest discover -s tests_v2

# 4. 验证未标定真机 CLI 被门禁拒绝（预期退出码 2）
/home/jj/projects/robotics-codex/.venv/bin/python teleop_v2.py --mode hardware
```

### 只读 ROS Shadow 入口（仅观察，不连接控制端口）

仅当现场已运行 Touch 与 UR3 状态镜像话题时使用，不会建立任何 UR 控制连接、不发布任何运动指令（需使用同时包含 ROS 2 `rclpy` 与 `ruckig` 的 Python 环境，如已配置 `--system-site-packages` 的 `.runtime/smooth-trial-venv/bin/python`）：

```bash
# 仅在已 source ROS 2 环境后使用带 ruckig 的虚拟环境执行（若有标定清单可通过 --calibration 传入；
# 多主机时钟存在轻微漂移时须先同步 NTP/chrony，并可显式配置 --max-future-skew-s，上限 0.05 s）
.runtime/smooth-trial-venv/bin/python teleop_v2.py --mode shadow --target-mode pose_6d --duration-s 10
```

输入 `r` 回车建立中立位并记录候选目标，输入 `s` 或 `q` 回车或按 `Ctrl+C` 停止。

> **Shadow 模式注意事项**：
> - **跨主机时钟同步**：`max_future_skew_s` 默认严格为 `0.0 s`（单机零未来偏差）；若 Touch 或 UR3 驱动运行在另一台主机上，必须部署 NTP/chrony 同步时钟，并可通过 `ControlConfig.max_future_skew_s` / `--max-future-skew-s` 显式配置容忍上限（`[0.0, 0.05] s`）。
> - **`speed_scaling` 字段语义**：ROS `/ur3/actual_joint_states` 不携带 CB3 RTDE 真实速度缩放比例，因此 shadow 模式中录制的 `speed_scaling` 固定占位为 `1.0`，**不代表**真实 CB3 控制器速度缩放。

---

## 3. 坐标系、单位与 6D 映射公式

### 3.1 坐标系与单位约定

- **Geomagic Touch 位姿输入**（`/phantom/phantom/pose`）：底层驱动默认毫米，ROS `PoseStamped` 已显式除以 1000 转为**米（m）**，四元数顺序为 **`xyzw`**，默认 `frame_id` 为 `/map`；若直接传入毫米数据，需显式声明 `units="mm"` 由 `PoseSE3.from_touch_pose` 转换。
- **Touch 驱动平移与姿态基系修正（`touch_rot_basis`）**：仓库内 `omni_state.cpp` 发布 `/phantom/phantom/pose` 时，位置显式做了 `(Tx, -Tz, Ty) = Rx(+π/2) · t_HD` 变换（将 OpenHaptics `Y` 向上/`Z` 朝向人转到 `/map` `Z` 向上/`Y` 向前），而姿态使用行向量 `hduQuaternion(rotation_offset * rotation)`（列向量等价为 `R_pub = R_HD · Rz(-π/2)`），相对空间旋转 `R_pub · R_pub,0^T = R_HD · R_HD,0^T` 会完全抵消 `Rz(-π/2)` 而停留在 OpenHaptics `HD` 基系中。`teleop_v2` 不改动只读基线 C++ 驱动，而通过 `MappingConfig.touch_rot_basis` 显式对齐：预设常量 `OMNI_STATE_ROT_TO_MAP_BASIS = Rx(+π/2)`（`MappingConfig.for_omni_state_driver()`）将角增量转换到 `/map` 基系，使平移与旋转在 3 轴及任意 3D 轴上严格一致；同时提供纯离线/只读三轴对齐估计函数 `estimate_touch_alignment_from_axes()` 供现场零机械臂运动核验。
- **UR3 控制器坐标系**（`/ur3/actual_tcp_pose`）：位置单位为**米（m）**，`frame_id` 为 `base`（UR 控制器 Base 坐标系）。
- **URDF `base_link` 与 `base` 差异**：名义 URDF（`ur3_nominal.urdf`）中 `base_link` 遵循 ROS REP-103（X+ 向前），而 UR 控制器 `base` 相对 `base_link` 绕 Z 轴旋转 $\pi$ 弧度。`UR3Kinematics(base_frame="base", tip_frame="tool0")` 自动沿 URDF 固定关节链完整解析该 $\pi$ 旋转，不手工硬编码抵消。
- **显式 TCP 偏置**：历史 UR3 控制器 TCP offset 为零，**严禁将 `flange`/`tool0` 误当作新装 Robotiq 夹爪中心**。`TcpOffset(xyz, rpy, calibrated, source)` 必须显式配置，默认保持零偏置且 `calibrated=False`。

### 3.2 耦合 6D 相对位姿映射公式

开机、重置或清除故障后系统保持 `PAUSED`；仅在显式 `arm()` 时以当前实测位姿建立锚点 `(p_robot_anchor, R_robot_anchor)` 与 `(p_touch_anchor, R_touch_anchor)`：

$$
p_{\text{target}} = p_{\text{robot\_anchor}} + s \cdot R_{\text{align}} (p_{\text{touch}} - p_{\text{touch\_anchor}})
$$

$$
R_{\text{rot\_eff}} = R_{\text{align}} R_{\text{touch\_rot\_basis}}, \quad R_{\text{target}} = R_{\text{rot\_eff}} \left(R_{\text{touch}} R_{\text{touch\_anchor}}^{\mathsf{T}}\right) R_{\text{rot\_eff}}^{\mathsf{T}} R_{\text{robot\_anchor}}
$$

- 位置与姿态联合求解（**禁止欧拉角直接相加**，不将前 3 轴与后 3 轴拆成解耦子问题）。
- `R_align` 与 `R_touch_rot_basis` 均必须通过严格 $\mathrm{SO}(3)$ 校验（正交且 $\det = +1$），并同时记录在每回合 `episode_meta.json` 与 `PoseAnchorSnapshot` 中。
- 四元数双覆盖符号翻转（$q$ 与 $-q$）产生完全相同的旋转矩阵与连续四元数半球输出。
- **独立姿态锁（`set_orientation_lock`）**：锁定时冻结目标旋转矩阵，平移仍跟随；解锁时以当前 Touch 姿态与冻结旋转重新对齐锚点，切换无跳变。
- **离合与重锚（`disengage_clutch` / `reanchor`）**：脱离时保持目标位姿，允许重新摆放手柄；重锚后无位置/姿态跳变。
- **灰白键用途保留**：Touch 灰键（关闭）与白键（打开）严格保留给夹爪控制（`GripperButtonPolicy`，当前作为已单测的独立策略模块提供，在仅开放离线/只读 shadow 的本阶段尚未在 `runner.py` 接入实体夹爪写通道），不擅自抢占为离合或姿态锁。

---

## 4. 控制与安全边界

- **固定周期与无补发突发**：按 CB3 设计运行在 `125 Hz`（8 ms 周期）；超时延迟超过 `16 ms`（`max_lateness_s`）立即锁存 `FAULT`，下一次节拍锚定实际唤醒时间，绝不压缩间隔补发突发。
- **保留门限与轨迹参数**：
  - 最大目标速度：`0.1 rad/s`（由 Ruckig 在线规划器执行，不依赖 `servoJ` SDK 未使用参数）
  - 参考加速度 / 加加速度：`0.3 rad/s²` / `1.0 rad/s³`（规划器生成约束，非实机认证物理上限）
  - 跟踪差检查：`0.08 rad`（实测关节位置 vs **上次成功提交**目标，区分候选、成功提交与实测）
  - 数据新鲜度：`0.30 s`（同时校验源墙钟时间戳与接收单调时钟，拒绝重复帧与倒序帧；单机默认 `max_future_skew_s = 0.0 s`，多机 shadow 须配 NTP/chrony 后方可按需放宽至 `<= 0.05 s`）
  - 单轮时长上限：最大 `90.0 s`（发布启动默认30秒，到时转入 `PAUSED`）
- **状态机与串行拥有者**：
  - 仅允许 `PAUSED` / `ARMED` / `FAULT`；通信恢复不自动 `ARMED`；`clear_fault()` 仅回到 `PAUSED`。
  - **故障清除边界（故障安全）**：`TeleopControlCore.clear_fault()` 仅清除 `ik_worker`、`gripper_port` 与三个邮箱的普通错误，**故意不自动清除相机（`CameraHub`）或录制器（`AsyncRecorder`）错误**——若发生相机或录制器故障，`clear_fault()` 虽可回到 `PAUSED`，但后续 `arm()` 会持续拒绝，必须先由外部显式排查并调用 `CameraHub.stop()` + `CameraHub.clear_error()` 或重建 `AsyncRecorder` 会话。
  - 伺服发送与暂停/故障停止共享同一拥有者锁并检验 `epoch`，保证停止后绝不发出旧候选指令。
  - **停止失败锁存与显式恢复（R1 / R4-01 / R4-02 / R5-01）**：
    - `GripperWorker` 为每次 `request_stop()` 分配单调停止代次 `stop_seq`，严格区分“停止执行进度（`pending`/`confirmed`/`failed`）”与“必须显式恢复锁存（`stop_unconfirmed`）”（不把 USB 写放进伺服线程，不自动重试运动写）。
    - 若机械臂 `stop_servo()` 返回 `False`/抛异常，或夹爪停止请求立即可判失败，或夹爪异步停止写入在控制器进入 `PAUSED`/`FAULT` 之后才失败，或显式恢复有界等待超时，系统均立即进入/保持 `FAULT` 并锁存 `stop_unconfirmed=True`。
    - **锁存寿命保证（R5-01）**：软件停止迟到 ACK 仅清除 `pending` 执行进度，**绝不自动清除已锁存的 `stop_unconfirmed`**；在停止仍 `pending` 或 `stop_unconfirmed=True` 期间，均拒绝普通 `clear_fault()` 绕过与重新 `arm()`（从未失败的正常 `pending → confirmed` 后仍可直接显式 `arm()`）。
    - 显式恢复仅能通过完整成功执行 `confirm_stop_and_clear_fault(physical_standstill_verified=True)` 解锁：严格区分软件停止确认与物理静止，最多执行一次有界软件停止确认（含对异步夹爪停止的有界等待 `gripper_stop_wait_s`），基于邮箱单调错误代次 `error_gen` 要求收到**严格晚于最新故障代次**的新鲜静止机械臂反馈（`max|qd| ≤ stationary_vel_rad_s`），最后按错误代次原子 `clear_error_if_gen()` 清理邮箱（恢复期间任何步骤失败或并发产生新故障均保持 `FAULT` 与 `stop_unconfirmed=True`）；全部通过后仅回到 `PAUSED`（绝不自动 `ARMED`）。
  - **后台线程退出超时与单拥有者保护（R2）**：`GripperWorker`、`CameraSampler`/`CameraHub` 与 `IKGoalWorker` 为每次运行创建独立退出 `Event`；`CameraSampler.start()` 在锁外执行慢设备 `source.start()` 避免阻塞 `check_health()`；`stop()` 若 join 超时，保留仍存活线程引用、锁存超时错误、拒绝 `clear_error()` 掩盖与 `start()` 重启（防止出现双 USB/相机/IK 拥有者），仅在旧线程确认终止、再次 `stop()` 完成收尾并显式 `clear_error()` 后才允许重新启动；清理调用者逐项尝试释放其余资源并记录全部退出错误。
  - **退出不自动 Home/park，不停止既有进程，不自动激活夹爪或重试夹爪写动作**。
  - **严格校准清单反序列化**：`CalibrationManifest.from_json_file()` 严格要求 JSON 顶层为对象、布尔字段为原生 JSON `true/false`（拒绝 `"false"`/`"0"`/`1`）、字符串字段为原生 JSON 字符串（拒绝 `null` 转为 `"None"`）、数值数组元素为有限实数（拒绝 `bool`）。

---

## 5. 输出数据格式

离线/shadow 运行输出默认分别写入 `.runtime/rewrite-v2/runs/<timestamp>/` 与 `.runtime/rewrite-v2/runs/shadow-<timestamp>/`（**不每周期同步写小 JSON 文件**）：

- `config.json`：本次运行模式、控制配置与 `CalibrationManifest` 校验结果（含 `hardware_blockers`）。
- `summary.json`：运行指标汇总（`committed_ticks`、`recorded_frames`、`recording_counts`、`recorder_health_error`、`stop_unconfirmed`、`stop_errors`、`servo_compute_s` 均值/p95/最大值、`cycle_gap_s` 均值/p95/最大值、`cleanup_errors`；离线模式另含 Ruckig 速度/加速度/jerk 上限核验、IK 最大残差、慢 I/O 隔离与夹爪统计）。
  - **录制计数语义（R3）**：`recording_counts` 显式区分 `enqueued_records`（已入内存队列）、`buffered_records`（已写入 Python 用户态缓冲流 `stream.write`）、`flushed_records`（`stream.flush()` 成功刷新到操作系统页缓存；**不等同于 `fsync` 或掉电持久化保证**）。跨回合切换或关闭时的任何 `flush()`/`close()` 异常都会收集并传播到 `recorder.check_health()`、`cleanup_errors` 与非零 CLI 退出码；单流失败仍会继续清理其余流，且始终尝试落盘 `summary.json`（磁盘不可写时在 stderr 报错并返回非零退出码）。
- `episode_<k>/episode_meta.json`：每回合独立保存中立位锚点、实测初始关节与 FK 位姿、映射与 TCP 配置、相机元数据。
- `episode_<k>/telemetry.jsonl`：后台录制线程按 `record_hz`（默认 10 Hz）缓冲追加的 JSONL 记录，每行包含：
  - `episode`、`frame`、`record_unix`、`record_monotonic`
  - `arm_source_unix`、`touch_source_unix`、`gripper_observed_unix`
  - `touch_input_pose`、`touch_input_joints`、`target_pose`、`target_q`、`candidate_q`、`committed_q`、`actual_q`、`actual_qd`、`tracking_gap_rad`
  - `planned_v`、`planned_a`、`speed_scaling`、`orientation_locked`、`clutch_engaged`
  - `gripper_actual`、`gripper_requested`
  - `cameras.<name>.{source_unix, recv_monotonic, seq, color_file, depth_file}`
- `episode_<k>/cameras/<name>/<frame>_color.npy` 与 `<frame>_depth.npy`：异步线程落盘的图像与深度数组。

---

## 6. 上机前检查清单（历史记录，现场已完成；换机/重新标定时对照）

在考虑任何实体 UR3 CB3 运行之前，**以下全部项目必须现场逐一完成并留存证据**（任何一项缺失都会被 `CalibrationManifest.hardware_blockers()` 拒绝）：

1. **双轮独立审查与 MuJoCo 闭环仿真复核**：本重写须先后通过独立审查（Codex / Claude Opus 5.5）并在 MuJoCo 物理仿真中验证闭环跟踪、不可达、陈旧反馈、慢 I/O 与停止行为。
2. **实机控制器运动学标定（非名义 URDF）**：从现场 CB3 PolyScope 3.15 控制器提取实际 DH 校准参数生成专属 URDF（不得使用 `ur3_nominal.urdf`），实测核验模型 FK 与控制器 `/ur3/actual_tcp_pose` 在工作区多点位上的位置误差 $\le 2\text{ mm}$、姿态误差 $\le 0.01\text{ rad}$。
3. **新夹爪 TCP 偏置标定**：实测标定当前 Robotiq 夹爪中心相对 `tool0` 的 `xyz` 与 `rpy` 偏置，禁止继续使用历史零偏置代替新夹爪中心。
4. **Touch → UR base 对齐矩阵 `R_align` 与姿态基系 `touch_rot_basis` 现场核验**：根据现场 Touch 摆放方位，可用 `estimate_touch_alignment_from_axes()` 以零机械臂运动只读方式核验 3 个正交平移方向与 3 个旋转轴方向（确认是否与 `OMNI_STATE_ROT_TO_MAP_BASIS = Rx(+π/2)` 一致），并写入校准清单（`touch_r_align_calibrated=True`、`touch_rot_basis_calibrated=True`）。
5. **CB3 PolyScope 3.15 RTDE 现场兼容性与看门狗验证**：验证 `ur_rtde` 常驻控制脚本在 PolyScope 3.15.x 上的上传、125 Hz `servoJ`、`setWatchdog`、`servoStop` 与异常退出行为（严禁套用 e-Series remote-mode 接口）。
6. **真机硬件接入与现场安全核验**：当前 `teleop_v2.py --mode hardware` 显式禁用；正式接入前需将 `RtdeArmBackend`、`RobotiqModbusAdapter`（串行端口 `/dev/serial/by-id/...`）、`ExistingCameraAdapter`（当前现场已拆除 Orbbec，仅保留 RealSense）接入现场交互式终端入口，并由现场操作员确认独立急停、工作区无障碍与无旧控制器并发运行。
7. **历史冻结问题现场复核**：历史诊断中观察到的指令提交/实际目标严重偏差、tracking 暂停与少量已恢复 CRC 尚无证据唯一归因于调度抖动，实机试跑需对照独立实时反馈逐项核实。
