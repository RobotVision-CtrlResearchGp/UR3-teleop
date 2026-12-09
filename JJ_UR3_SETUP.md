# 专属 UR3 / Touch 环境

2026-11-24 当前配置：Orbbec 已拆走，仅用 RealSense D435；夹爪改为独立 USB-RS485。
采集入口 `bash scripts/teach-jj.sh` 已选用 `usb_modbus`，原始开闭端点 3/227，速度/力 30/20，
暂停时继续每 0.1 秒读取夹爪状态。启动保持暂停，不回 Home、不激活/打开夹爪。
2026-11-24 晚间按操作者要求更新采集映射：`teach-jj.sh` 使用
`--touch-scale 1 --touch-input-limit none`，取消相对中立位的 ±0.15 rad 目标范围及配套实测范围检查。
映射为关节增量 1:1：waist→肩底座正向，shoulder→肩关节反向，elbow→肘关节反向，
pitch→wrist_1 正向，yaw→wrist_2 正向，roll→wrist_3 正向；不是末端 XYZ 的笛卡尔映射。
`r` 后首个样本锚定当前真机与 Touch 姿态，后续相邻角度样本连续解绕，不在相对起点 ±180° 处反向跳变。
速度仍为 0.1 rad/s；0.08 rad 跟踪误差、0.30 秒新鲜度、通信故障暂停和 30 秒单轮保留。
不改动控制器本身的关节/安全设置。新建数据会话记录 `joint_range_rad: null`、`touch_scale: 1`。
本段取代下方历史首轮采集的 1/4 比例及 ±8.59° 描述；独立旧联动入口 `touch-mirror-jj.sh` 未改。

参考起始姿态沿用项目现有 Home，UR 六关节顺序、单位为度：

| shoulder_pan | shoulder_lift | elbow | wrist_1 | wrist_2 | wrist_3 |
| --- | --- | --- | --- | --- | --- |
| 91.5930 | -100.7203 | 80.8329 | -61.7706 | -96.0506 | -362.5276 |

这是参考角度，不是更换夹爪后已经验证的安全位姿；现场需核对台面、夹爪和周围障碍物间隙。
程序不自动执行该姿态，也不自动规划到它的路径；操作者在示教器完成摆位后再建立 Touch 中立位。

当前操作与保存位置见 [command.md](command.md#当前真机采集单台-realsense--usb-夹爪)；
本文下方双相机、native 夹爪及拆除夹爪的记录为历史状态，不能当作当前硬件配置。

本机配置在 `config/jj-ur3.env`：机器人 `192.168.1.120`，Touch 源 ROS 域 0，项目 ROS 域 73。环境复用项目现有的 `.venv`、ROS 2 Jazzy 和 Touch 驱动，不存储账号密码。

2026-11-25 输入恢复记录：Touch旧采样器在 `HD_COMM_ERROR` 后继续发布缓存关节值，
导致话题有频率而映射目标不变化。已重启设备采样服务并修复驱动的采样时间/无效样本处理，
不再将发布时刻当设备采样时刻。实际手柄移动验证已恢复；只看消息频率不能证明手柄输入有效。
今天 `data/2026-11-25_14-11-04` 的最初三个回合已写 `input_validation.json` 标记，
原图像和记录不删除；恢复后现场按 `n` 建立新回合与新中立位。

在新终端激活：

```bash
cd /home/jj/projects/UR3-teleop
source scripts/activate-jj.sh
```

本机默认保存到项目 `data/`。`config/jj-ur3.env` 的 `UR3_DATA_DIR`、两个 teleop
启动脚本和 Python 直接入口使用同一默认值；可用环境变量或 `--save-path` 改存储盘，
后者优先。采集内容位于 `<数据根目录>/<日期时间>/<回合>/`，
`--save-commands` 的 CSV 位于同一根目录的 `cmds/`。`~` 会按当前用户展开。
匹配本机路径后的完整命令见 [command.md](command.md)。

检查 Touch 中继及实时数据：

```bash
bash scripts/touch-relay.sh status
ros2 topic echo --once --qos-reliability best_effort /phantom/phantom/joint_states
```

如中继未运行，而已有 Touch 驱动正在域 0 发布数据，可运行 `bash scripts/touch-relay.sh start`。不要重复启动已运行的 Touch 驱动。中继只转发关节与按键，不控制真机或提供力反馈。

`scripts/teleop.sh` 是真机控制入口：它启动时会立即回零和打开夹爪，随后根据 Touch 的绝对关节映射控制机械臂。当前 home 姿态、映射、夹爪型号和连接方式及停止路径尚需现场核验；不要将网络或 Touch 数据验证视作运动验证。首次使用前请由现场操作人员确认运动空间及独立急停，并安排受控的首次运动检查。

## 两台相机

专属配置指定 RealSense D435（序列号 `922612070843`）及 Orbbec Gemini 305（序列号 `CV28460000FJ`），依次对应 `camera_0`、`camera_1`。实际安装位置及画面方向仍需现场核对。检查两路彩色和深度采集，不连接机器人：

```bash
source scripts/activate-jj.sh
python scripts/check-jj-cameras.py
```

专属真机入口为 `bash scripts/teleop-jj.sh`，先检查两台相机，再启动会立即产生机器人运动的真机程序。采集检查与随后重新打开设备之间可能发生断连，程序运行中的采集状态仍需监控。

D435 已验证彩色与深度帧。Orbbec 的 USB 节点对用户 `jj` 缺少写权限，SDK 不能读取序列号或打开设备；此权限问题是否是唯一原因仍需修复后确认。已准备仅匹配该设备的规则 `config/99-jj-orbbec.rules`；管理员安装规则并重载后，重新插拔 Orbbec 以应用：

```bash
sudo install -m 0644 config/99-jj-orbbec.rules /etc/udev/rules.d/99-jj-orbbec.rules
sudo udevadm control --reload-rules
```

重新连接后运行上面的相机检查。规则仅授予 video 组访问此序列号的设备；需要管理员密码，不要使用 chmod 777。

夹爪后端默认 native（机器人 63352 端口），实物及连接方式尚未确认；USB Modbus 需要指定正确设备路径。退出此环境请关闭终端。

## 首轮受控真机示教（2026-11-23）

用户已确认在现场可用硬件急停，夹爪接 UR 控制器。镜像只负责实测姿态显示，
控制与录制使用新增入口 `bash scripts/teach-jj.sh`，原来的两个 teleop 入口仍保留旧启动行为。

启动后保持暂停：不回 Home、不激活夹爪、不打开手指。两台相机开始采集，
连接机器人与夹爪仅用于就绪状态；未激活的夹爪可以被读取，但不能通过开始示教的检查。
启动前检查曾读到 Robotmode IDLE / Safety NORMAL / Program running false，
夹爪 ACT=0、STA=0、FLT=0；这份记录不能代替操作前的新鲜检查。

已经启动的终端会话可在主机或 SSH 终端进入：

```bash
tmux attach -t ur3-teach
```

仅检验 Touch → 真机 → Isaac 联动时，使用 `bash scripts/touch-mirror-jj.sh`。
镜像服务沿用 `bash scripts/ur3-mirror.sh start`，Isaac 保持 MIRROR；它读取实际关节角，
不会直接显示 Touch 目标。新入口关闭相机及数据集录制，避免图像写入积压中断联动。
Touch 相对关节变化缩小为 1/4；例如手柄关节变化 20°，真机目标变化 5°。
真机原有 ±0.15 rad、0.1 rad/s 和每轮 30 秒限制保留，手柄允许的对应变化约 ±34°。
联动入口使用 `--touch-input-limit clamp`：手柄超出对应范围后，目标限制在每关节 ±0.15 rad，
不会仅因这个输入超限而暂停；实际目标仍逐步限速到边界，再继续移动手柄也不扩大真机范围。
终端每轮首次触及边界时提示关节名；需继续向同方向试动时，先 `s`，重新摆好 Touch 后 `r` 建立新中立位。
默认 `teach-jj.sh` 仍使用超限暂停；实测逃逸、跟踪差、非有限输入、陈旧数据与 30 秒检查继续生效。
修订依据是手柄自然活动触发了输入幅度门限，未扩大已授权的机器人目标范围；离线检查涵盖正反向饱和、
限速及其他故障拒绝，旧的超限失败记录保留，修改后的现场跟随效果尚待验证。
活动范围现可独立设置：`--teach-joint-range-deg` 接受一个角度（六关节统一）或六个角度，
顺序为 shoulder_pan、shoulder_lift、elbow、wrist_1、wrist_2、wrist_3。
`UR3_TOUCH_JOINT_RANGE_DEG` 是联动脚本使用的统一角度，`UR3_TOUCH_SCALE` 独立控制手柄比例。
未指定新范围时保留原值；是否扩大需要按现场可用范围决定，不能把 ±20° 或 ±30°当成通用安全值。
当前联动脚本配置已按操作者同意的第一档设为每关节相对中立位 ±20°，Touch 比例仍为 1/4，
速度仍为 0.1 rad/s；这是本次试验范围，不是 UR3 的机械限位或现场碰撞验证结果。
实测位移检查随每关节配置同步，允许目标范围外 0.05 rad 的监测余量；0.08 rad 跟踪差、
0.1 rad/s 速度、0.30 秒新鲜度和 30 秒单轮时长保留。离线检查覆盖配置生效、不同关节范围、
非法参数拒绝及速度不变；不证明现场碰撞空间或运动响应已验证。
这是降低灵敏度后的工程设置，现场跟随和停机响应仍需验证。启动仍暂停，按 `r` 开始、`s` 暂停，
双键在此入口不启用录制。
2026-11-23 操作者确认实体夹爪已拆走：联动入口增加 `--no-gripper`，不连接夹爪、不查询其状态，
夹爪按键不发送指令。机器人的 RUNNING/NORMAL、实测关节反馈及其他限制保留。
如果另行启用无夹爪录制，夹爪值为 -1，sync 中 `gripper_present=false`，不能视为开合测量值。
Isaac 场景中既有虚拟夹爪暂时仍保留，但不代表真机装有夹爪。

操作步骤：

1. 在 UR 示教器完成初始化、释放刹车，确认 Robotmode RUNNING；激活 Robotiq 夹爪。
2. 将 Touch 放在舒适位置，确认动作范围无障碍，在该终端按 `r`。
3. 程序重新检查真实反馈新鲜度、RUNNING/NORMAL、没有其他 UR 程序运行和夹爪 active。
   首个有效 Touch 样本只建立当前位置中立位，不发送初始运动命令；后续样本才开始小幅跟随、保存。
4. 单独灰键/白键沿用连续夹爪闭合/张开；双键仅切换录制，机械臂跟随仍继续。
5. `s` 暂停跟随和录制并请求软件停止，不回 Home、不关闭反馈 socket。
   重新摆好 Touch 后 `r` 在当前真机姿态重新建立中立位；`n` 新建回合并重新开始。
6. `q`、`s`、`f` 均暂停并保留控制终端；Ctrl+C 退出。暂停不删除数据、不回 Home。

首次试动的固定软件门限：每关节相对中立位 ±0.15 rad（约 8.6°），
目标变化 ≤0.1 rad/s（约 5.7°/s），每轮最长 30 秒；Touch/实测反馈超过 0.30 秒陈旧、
输入非法、实测逃逸 ±0.20 rad、命令跟踪差超过 0.08 rad、相机帧缺失/陈旧或写入队列积压时暂停。
这些值是本次空载首轮检查的保守工程设置，未经机器停机预算或现场碰撞风险标定，
不是认证安全限制。软件暂停尝试发送 `stopj(0.5)` 和夹爪 GTO=0；提交请求不证明实体已经停止，
现场硬件急停保持独立，实际停机响应仍需操作者在受控条件下核验。

新增控制分支的离线回归：`python scripts/check-guarded-teach.py`，用模拟控制器验证
无自动 Home/夹爪动作、IDLE/夹爪未激活拒绝、首次中立位不动、幅度/速度/时间限制、
NaN 拒绝及暂停后不会因新数据自动恢复。该结果不等于真实运动或停止验证。

保存根目录仍由 `UR3_DATA_DIR` / `--save-path` 决定：

- `<日期时间>/<回合>/joint_states`、`actions`：实测关节和实际发送的有限速目标，末尾附夹爪实测位置。
- `camera_0` / `camera_1` 和相应 `_depth`：RGB、毫米 uint16 深度。
- `sync/<帧>.json`：Touch 时间、实测反馈时间、发送时间、各相机时间、Touch 输入和动作。
- `teach_reference.json`：该回合最近一次建立的中立位和首轮门限。
- `<日期时间>/operator_status.json`：PAUSED / ARMED / READY / RECORDING 与原因。
- 根目录 `cmds/*.csv`：实际提交的 URScript（包含软件 stop 请求）。

本入口只记录关节空间示教，不生成笛卡尔 pose_states / pose_actions 标签。
相机和关节是带时间戳的近时采集，尚未验证硬件同步、动作成功或数据可用于抓取训练。
