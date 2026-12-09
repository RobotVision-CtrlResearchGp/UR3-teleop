# 本机 UR3 / Touch 命令记录

适用项目：`/home/jj/projects/UR3-teleop`，Ubuntu 24.04 / ROS 2 Jazzy / 项目 `.venv`。
本文件已将师兄原来的命令匹配到本机路径。原笔记备份在 `.runtime/docs/command.original-20261123.md`。

## 激活与保存位置

在主机的新终端执行：

```bash
cd /home/jj/projects/UR3-teleop
source scripts/activate-jj.sh
printf 'Python: %s\nROS domain: %s\nData: %s\n' "$VIRTUAL_ENV/bin/python" "$ROS_DOMAIN_ID" "$UR3_DATA_DIR"
```

默认数据根目录为 `/home/jj/projects/UR3-teleop/data`，由 `config/jj-ur3.env` 按项目位置推导。
直接运行 Python 与两个 teleop 启动脚本均使用同一规则：
`--save-path` 优先于 `UR3_DATA_DIR`，未设置时使用项目 `data`。
`~` 会展开成当前用户的家目录，相对路径按启动时的工作目录解析。

```text
data/
├── YYYY-MM-DD_HH-MM-SS/
│   ├── cameras.json            # 启用相机时的配置
│   ├── 0/                      # 第一个回合
│   │   ├── joint_states/
│   │   ├── actions/
│   │   ├── pose_states/
│   │   ├── pose_actions/
│   │   ├── camera_0/           # 启用对应相机时创建
│   │   ├── camera_0_depth/
│   │   ├── camera_1/
│   │   └── camera_1_depth/
│   └── 1/                      # 新回合创建时出现
└── cmds/                       # 仅 --save-commands 时生成 CSV
```

需要改存储位置时，设置 `UR3_DATA_DIR`，或在下面的真机命令末尾加
`--save-path /实际存储盘/UR3-data`；命令 CSV 也跟随所选根目录。
不会自动搬动原有数据。

## Touch 输入与 Isaac 仿真

主机现有 Touch 驱动在 ROS domain 0，项目使用 domain 73。
已有驱动运行时，用单向中继接入，不要重复打开同一设备：

```bash
bash scripts/touch-relay.sh status
# 确认中继未运行时再启动：
bash scripts/touch-relay.sh start
```

以下命令控制虚拟 UR3：

```bash
bash scripts/isaac-ur3.sh start
bash scripts/isaac-ur3.sh hold
# 把 Touch 放到舒适位置后建立中立位并跟随：
bash scripts/isaac-ur3.sh calibrate
```

网页：<http://100.82.35.110:8211/>，观看电脑需连接 Tailscale。
仿真使用中立位增量、速度和地面检查，详见 [Isaac 说明](isaac/README.md)。

仅在没有其他 Touch 驱动、且本项目私有厂商配置已完成时，才手动启动本项目驱动：

```bash
source scripts/activate-jj.sh
ros2 launch omni_common omni_state.launch.py
```

本项目 ROS 安装位于 `.runtime/ros/install`，激活脚本会自动加载。
不用旧的 `source install/setup.bash`，也不用 `conda activate haptic_teleop`。
Touch 的 `/dev/ttyACM0` 编号可能改变，确认设备时使用 `ls -l /dev/serial/by-id/`。
权限问题按设备的组/udev 规则处理，不使用原笔记里的 `chmod 777` 或通配串口授权。

## 当前真机采集：单台 RealSense + USB 夹爪

2026-11-24：Orbbec 已拆走，当前只采集 RealSense D435（922612070843）的彩色和深度。
`config/jj-ur3.env` 中 `UR3_CAMERA_1` 为空，启动检查和采集均跳过空相机槽位。
USB 夹爪路径为 `/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_AB0MLQCE-if00-port0`，
站号 9、115200/8N1。本次完整开合实测原始位置为张开 3、闭合 227，速度/力使用 30/20。

启动采集前，确认机械臂初始化完成、真实反馈和 Touch 输入持续更新；关闭其他占用夹爪的程序。
当前采集会话若已经存在，先进入会话，不要重复启动：

```bash
tmux attach -t ur3-teach
```

需要新启动时使用：

```bash
cd /home/jj/projects/UR3-teleop
bash scripts/teach-jj.sh
```

此入口启用单相机 RGB-D、USB 夹爪、关节状态和动作保存，启动保持暂停：
不回 Home、不打开夹爪、不复位/激活夹爪。USB 状态每 0.1 秒读取一次，暂停期间继续读取。
若夹爪尚未激活，需先单独检查和激活；采集程序不会自动处理。

- `r`：检查 RUNNING/NORMAL、反馈新鲜度和夹爪就绪；建立当前中立位，开始跟随和录制。
- `s`：暂停跟随和录制，分别尝试停止机械臂与 USB 夹爪，不回 Home。
- `n`：新回合并开始；`q`/`f`：暂停并保留数据；Ctrl+C：退出。
- 按住灰键/白键：逐步闭合/张开夹爪；双键：切换录制，跟随仍继续。

本采集入口按操作者要求使用 `--touch-scale 1 --touch-input-limit none`：
关节增量 1:1，取消每关节相对中立位 ±0.15 rad 的目标范围及配套实测范围检查，
按相邻样本连续解绕以处理跨圈。该映射是关节空间映射，不是末端 XYZ 映射。
仍保留 0.1 rad/s 速度、0.08 rad 跟踪误差、0.30 秒新鲜度和每轮 30 秒检查，
不改动 UR 控制器本身的安全设置。通信、夹爪状态、反馈或采集检查失败时暂停；恢复通信不会自动恢复运动。
参考起始角度（UR 六关节顺序、单位度）为
`[91.5930, -100.7203, 80.8329, -61.7706, -96.0506, -362.5276]`。
这是项目既有 Home，尚未验证更换夹爪后的现场间隙；不自动执行回位，操作者在示教器摆位后再按 `r`。
软件停止请求不能代替现场独立急停，USB CRC 错误原因尚未完全定位。
反馈 CRC 失败后只允许一次限时 FC03 重读；每次仍校验 CRC，超出 0.20 秒预算或连续失败暂停。
不会重发动作写指令；USB/相机工作后再次检查原有 0.30 秒输入新鲜度，拒绝迟到的运动指令。
ROS 夹爪反馈和 operator_status 的 link 字段记录 CRC/恢复/失败次数，恢复成功不代表底层无错误。

2026-11-24 晚间修复控制连接：UR 的 30002 端口也持续返回状态，旧代码只写不读，
长时间运行后曾积压约 16.5 MB，故障时主机继续发目标但控制器目标不更新，最终触发 0.08 rad 跟踪暂停。
新连接由专用线程持续读取并丢弃状态字节（实际测量仍来自独立 30013），不累积在内存中。
写入超时 0.2 秒，故障不自动重连或重放。暂停先关闭旧命令流，再经新连接仅提交一次 `stopj(0.5)`；
连接创建超时 2 秒，停止提交仍不等于执行或实体停稳，动态停机响应尚未验证。
保留实际跟踪门限及 `Program running: true` 拒绝开始；未扩大或重新加入相对角度范围。
USB通信恢复不再覆盖原来的暂停原因。`operator_status.json` 的 `arm_command_link`
包含读取字节数、接收年龄、线程状态和错误；这些是事件快照，需结合时间戳判断。
本机通信回归：`python -B scripts/check-ur-script-channel.py`，仅使用 socketpair，不连接硬件。

数据位于 `data/<本次时间>/0/`，只有 `camera_0` 和 `camera_0_depth`，
另有 `joint_states`、`actions`、`sync` 等；会话根目录的 `session_config.json`
保存实际后端、夹爪原始端点、速度/力和控制配置，`cameras.json` 保存相机配置。
夹爪反馈保持原始编码值，不归一化为 0–1。

检查命令：

```bash
source scripts/activate-jj.sh
python scripts/check-jj-cameras.py
python -B scripts/check-guarded-teach.py
python -B scripts/check-data-paths.py
```

`touch-mirror-jj.sh` 仍用于不录制、无夹爪的历史联动检查；本次采集使用 `teach-jj.sh`。
直接运行 `teleop-jj.sh` 或普通 `teleop_unified.py` 而不加 `--guarded-teach`
仍可能启动回 Home 和夹爪张开，不作为本次采集入口。

## 服务器观察窗口与真实夹爪显示

末端控制准备（2026-11-24 晚）：只读反馈服务新增 `/ur3/actual_tcp_pose`
（`geometry_msgs/PoseStamped`，UR控制器`base`坐标，米与四元数），Touch中继新增
`/phantom/phantom/pose`（保留设备自身坐标及源时间戳）。这两路数据目前不驱动真机；
采集控制仍为上文关节映射，尚未实现末端空间映射或指定坐标控制。
只读查询发现当前TCP工具偏置为零，反馈点是法兰原点；新夹爪夹持中心需要按实物尺寸配置或在示教器标定。
不能将Touch的`/map`与机械臂`base`直接视为同一坐标系，也不能将当前TCP直接当夹爪中心。

服务器桌面已登录时，`bash scripts/isaac-ur3.sh gui` 打开 Isaac 原生窗口，MIRROR 使用真实关节反馈。
`bash scripts/teach-jj.sh --camera-preview true` 打开采集进程内的彩色/深度预览，不另占用相机。
相机和 Isaac 窗口只用于观察；开始跟随仍在 `ur3-teach` 终端按 r。
USB 夹爪显示由同一采集进程的 `/ur3/gripper_feedback` 提供，MIRROR 面板显示原始编码位置及新鲜度。
采集进程退出后，夹爪显示会标记 STALE；不要再开第二个程序读取同一串口。
