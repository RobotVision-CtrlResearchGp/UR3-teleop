# teleop_v2 v2.3.1 实机操作与补充说明

> 本文记录当前现场用法。本地发布、桌面预览、单/双视角切换与后端接口参见
> [RELEASE_GUIDE.md](RELEASE_GUIDE.md) 和 [BACKEND_API.md](BACKEND_API.md)。

> 适用：UR3 CB3（PolyScope 3.15）+ Geomagic Touch + Robotiq 2F-85（USB-RS485）+ RealSense D435。
> 架构、坐标系公式、安全状态机见 [TELEOP_V2.md](TELEOP_V2.md)；本文只记录**现场用法与调试结论**。

## 1. 启动流程

### 一键启动双相机采集（30 Hz）

> 本节的一键启动与 30 Hz 采集工具链（`scripts/start-60hz-test.sh`、`collect_camera_data.py`、
> `camera_collection_preview.py`、`camera_episode_review.py`、`config/camera_collection.json`）
> 包含在源码仓库中，但**不包含在 tar.gz 发布包内**；发布包用法见 [RELEASE_GUIDE.md](RELEASE_GUIDE.md)。

双击桌面 **UR3 四窗口控制台（30Hz）** 图标（首次提示权限时，右键选择“允许启动”），
会打开遥操作输入、相机日志、双相机预览、回合审核四个窗口。
原 **UR3 本地相机（四窗口）** 图标也已统一到同一入口。也可在终端运行：

```bash
bash scripts/start-60hz-test.sh
```

启动器会复用或启动 Touch 驱动，等待独立双视角纯 RGB 采集器就绪，
显示独立本地相机预览窗口，再启动 `--no-recording` 的 125 Hz 遥操作。
暂停时也会显示相机画面，预览目标 30 fps、两台相机采集与对齐写盘节拍均为 30 Hz。
可用 `bash scripts/start-60hz-test.sh --preview-fps 60` 将预览目标设为 60 fps；
实际显示速度取决于桌面负载。该参数不改变采集频率。
左侧 `camera_0` 为第三视角 D435，右侧 `camera_1` 为腕部 D435I，均为 `640×480@30 fps`。
此配置也支持腕部相机当前的 USB 2.1 连接。
关闭预览窗口仅关闭画面；停止遥操作仍用终端 `s` / `q`。
保持 `PAUSED`，不会自动上电、移动或激活夹爪。
现场按 `r` 回车开始一轮 30 秒测试，`s` 暂停，再按 `r` 开始下一轮；`q` 退出并等待相机写盘完成。
采集器自动按遥操作回合分集；相机采集程序异常退出时，启动器通知遥操作退出。
Touch 驱动在测试退出后继续运行。已有遥操作/采集进程时拒绝重复启动，请先在原终端正常退出。

默认保存到桌面 **UR3采集数据** 文件夹（`/home/jj/桌面/UR3采集数据`）。
日志、启动参数和采集摘要保存在其中的 `<时间戳>/` 会话目录：
`collector.log`、`teleop.log`、`commands.json`、`camera/collect-*/summary.json`。
一键启动会分别打开 **遥操作输入终端** 与 **UR3 相机采集日志（只读）** 窗口。
相机帧率、队列、录制更新只出现在相机日志窗口，不刷新输入终端。
关闭相机日志窗口只关闭日志显示，不停止采集或遥操作；测试结束后日志窗口自动退出。

一键入口默认打开独立的 **回合审核 — 保留 / 丢弃** 窗口。每轮在 `s`、30 秒上限、
故障或退出后结束，待全部图像和状态写盘完成，该回合出现在待审核列表。
审核窗口顶部显示 **保存目录** 和实际回合保存位置，点击 **更改目录…** 可以选其他文件夹。
所选目录用于之后保留的待审核回合，并成为下一次启动的默认保存根目录；
正在写入的数据继续在本次会话目录完成写盘，之前已保留的回合不自动搬动。
选中回合后点击 **保留本回合**，数据保存到 `<所选目录>/collect-时间戳/episode_*`；
点击 **丢弃本回合** 并确认，会将数据移入 `discarded/episode_*` 回收目录，可手动恢复。
未确认的回合留在 `pending/episode_*`，不会自动保留或删除；审核不阻塞下一轮采集。
关闭审核窗口或退出测试后，未确认数据继续保留，审核窗口可以在测试退出后继续使用。
需要重新打开审核窗口时，在项目目录运行（把最后一个路径换成实际 `collect-*` 目录）：

```bash
.runtime/smooth-trial-venv/bin/python camera_episode_review.py /实际路径/camera/collect-时间戳
```

只有新增的一键启动会话默认要求审核，之前已录制的数据不作迁移或删除。
独立启动采集器时，可追加 `--review-episodes` 启用这一功能。
默认使用 `.npy` 原始 RGB，可运行 `bash scripts/start-60hz-test.sh --image-format jpg` 降低写盘量。
仅测相机 30 秒（不连接机械臂，无预览）：`bash scripts/start-60hz-test.sh camera-test`。
只检查启动参数：`bash scripts/start-60hz-test.sh --check`。
安装桌面图标：`/usr/bin/python3 scripts/install-60hz-launcher.py`。

### 分别启动两个进程

```bash
cd /home/jj/projects/UR3-teleop
source scripts/activate-jj.sh          # 提供 $UR3_GRIPPER_SERIAL_PORT / $UR3_CAMERA_0 与 ROS 环境
```

1. **Touch 驱动**（直连 Domain 73，250 Hz）：`ur3-collection-touch.service` 必须在运行；`ur3-touch-relay.service` 保持停止。
   驱动首次启动需把手柄**放回底座再拿出**完成校准，否则无 `/phantom/phantom/pose`。
2. **推荐启动命令（遥操作与相机采集已彻底拆分为两个独立进程）**：

- **终端 1：纯遥操作与映射程序（后续仅上传此套程序，无需任何相机配置）**：
  自动通过本机回环 UDP（`127.0.0.1:18765`，非阻塞零延迟）向外广播 125 Hz 机械臂与夹爪状态（`--state-udp-port 0` 可关闭）。

```bash
.runtime/smooth-trial-venv/bin/python teleop_v2.py \
  --mode hardware --target-mode pose_6d \
  --calibration config/teleop_v2_calibration.json \
  --ballistic --z-scale 1.5 --duration-s 30 \
  --max-velocity 1.4 --max-acceleration 20.0 --max-jerk 250.0 \
  --lookahead-s 0.03 --gain 700 \
  --gripper-port "$UR3_GRIPPER_SERIAL_PORT" --gripper-speed 50 --gripper-force 20 \
  --no-recording
```

- **终端 2：独立 30 Hz 相机与数据采集程序（不依赖 `teleop_v2`）**：
  相机配置独立放在 [config/camera_collection.json](config/camera_collection.json)（双相机纯 RGB `640×480@30 fps`、关闭深度与 `rs.align`、软件录制节拍 `30 Hz`）。默认 `--trigger teleop` 会自动跟随终端 1 的 `r` / `s` 启停回合（需要磁盘更轻可加 `--image-format jpg`，需要强制逐帧相机触发可加 `--sync-mode camera`）。

```bash
.runtime/smooth-trial-venv/bin/python collect_camera_data.py
```

*(当前 `config/camera_collection.json` 已包含腕部 D435I `239722071238`，采用 USB 2.1 实际支持的 `640×480@30 fps`。)*

3. **终端菜单**（均需回车）：

| 命令 | 作用 |
|---|---|
| `g` → `g yes` | 平滑（≤0.35 rad/s，可 Enter/Ctrl+C 中断）移到准备点 TCP≈`[0,-300,+100] mm`、夹爪竖直向下；**从不自动执行** |
| `p` | 刷新 Touch/UR3 位姿检查 |
| `r` | 武装并开始遥操作（先把手柄拿出底座放在中间） |
| `s` / `l` / `c` | 暂停 / 姿态锁 / 离合（重新摆放手柄） |
| `k` (`k yes`) | 清故障回到 `PAUSED` |
| `q` | 退出（不会自动回零、不会自动操作夹爪） |

推荐顺序：`g` → `g yes` → 手柄拿出底座 → `r`。每轮最长 30 s 后自动回到 `PAUSED`。

## 2. 功能说明（相对 v1 新增）

- **鼠标式变速缩放 `--ballistic`**：慢动作精细（默认 `0.6×`）、快动作大范围（默认 `2.5×`）；参数 `--min-position-scale 0.6 --max-position-scale 2.5 --ballistic-low-speed 0.025 --ballistic-high-speed 0.14`。
  Z 轴为锚点相对线性（`--z-scale`，默认 1.5），避免“快抬慢放”造成的向上漂移，保证能降到桌面 `z=0`。
- **边界切向滑行**：IK 在可达边界失败时，先把目标投影回可达半径（保持切向方向与 Z）重试，只拦截往外的分量；失败才 `HOLD`。贴着边界仍可左右平滑移动。
- **夹爪 `--gripper-mode hold_force`（默认）**：
  - **按住灰键**：只发一条闭合命令，夹爪匀速闭合；碰到物体由 Robotiq 固件按 `--gripper-force` 自动停住并保持（`gOBJ==2`，状态行显示 `grip=…(OBJ)`）。
  - **夹住后松开灰键**：保持夹持不松开；**空载中途松开**：停在当前开度。
  - **点一下白键**：直接完全张开。
  - 仍可选 `continuous`（逐步）/ `binary`。
  - 原因说明：直连 `omni_state` 只在按键**按下/松开边沿**发布一次，所以旧的“逐步”模式长按只动一小步。
- **ready 准备点 `g yes`**、`ik_max_iters=25`（IK 不再拖慢，`touch_age_ms` p95≈14 ms）、`--max-velocity` 上限 1.5 rad/s（`0.08 rad` 跟踪保护不变）。
- **D435 默认纯 RGB（关闭深度）+ 可配采集频率 `--record-hz`**：硬件模式默认 `save_depth=False`，不开启 D435 深度流与主机 `rs.align` 软对齐、不写 `*_depth.npy`（省下约 40% USB 带宽与磁盘 I/O 及大量 CPU 对齐算力；如需深度加 `--with-depth`）；需要更高对齐采集频率可加 `--record-hz 25`（整除 125 Hz 伺服周期且 ≤ D435 30 fps）。
- 遥测新增 `gripper_object_status`、`gripper_motor_current_ma`；输出位于 `.runtime/rewrite-v2/runs/hardware-<时间戳>/`。

## 3. 标定与硬件事实

- `config/teleop_v2_calibration.json`：`r_align = Identity`（人面向夹爪方向坐姿：推离胸口 = UR `+Y` 朝底座，右移 = `+X`，上抬 = `+Z`）。
- 垂直夹爪的可达范围（TCP 距 tool0 173.5 mm）：`Z=0` 约 `X=±450 mm`、`Y=-540…-120 mm`；`Z=+100` 约 `X=±400`、`Y=-500…-120`；`Z≥140 mm` 外圈会因肘部伸直（J3→0°）收缩到约 `r≈440 mm`，这是物理限制。
- 夹爪：open=3 / closed=227，端口用 `/dev/serial/by-id/...`。

## 4. 故障排查速查

| 现象 | 原因 / 处理 |
|---|---|
| `Unit ur3-collection-touch.service not found` | 临时 unit 已消失；用下面命令重建并启动（必须经 `bash -c` source 环境）：`systemd-run --user --collect --unit=ur3-collection-touch.service --working-directory=/home/jj/projects/UR3-teleop /bin/bash -c 'source scripts/activate-jj.sh; export ROS_DOMAIN_ID=73; exec ros2 launch omni_common omni_state.launch.py publish_rate:=250'` |
| `USB gripper not ready at arming` | 夹爪未激活；程序**不会**自动激活，需先在安全条件下手动激活后重启 |
| `A robot program is already running` | 控制柜残留脚本；Dashboard `29999` 发 `stop`，或示教器点停止 |
| `RTDE control script is not running` / 跟踪误差 0.0800 rad 且机器人没动 | RTDE 输入寄存器卡住或示教器弹窗；`q` 退出 → 清弹窗 → 示教器 `OFF`→`ON`→`Start`，再重试。启动阶段已每 80 ms 喂看门狗 |
| 手柄在底座内 `WARN: IN CRADLE/DOCK` | 拿出底座悬在中间再 `r` |
| 机械臂 `near 500mm reach edge` | 先 `g yes` 回准备点，不要在边缘启动 |
| 摄像头/串口被占用 | 先 `pkill -INT -f teleop_v2.py`，再确认 `ss -tnp \| grep 192.168.1.120` 无连接 |

## 5. 测试与基线

```bash
PYTHONDONTWRITEBYTECODE=1 /home/jj/projects/robotics-codex/.venv/bin/python -m unittest discover -s tests_v2   # 106 项
.runtime/smooth-trial-venv/bin/python teleop_smooth_trial.py --check-originals                                # 原仓库基线应无变化
.runtime/smooth-trial-venv/bin/python teleop_v2.py --version
```

## 6. 版本说明

- **v2.0.0**：由原 demo/重写版转为正式版——`run_offline_demo` 重命名为 `run_offline_selftest`（旧名保留为别名），移除“重写阶段禁用硬件”的提示文案；`--mode hardware` 为正式入口，仍保留 TTY + 校准清单门禁、显式 `r` 武装、`0.08 rad` 跟踪保护、`0.30 s` 新鲜度、退出不自动回零/不自动激活夹爪。

## 7. 已知限制

- 未做 Touch 力反馈；`hold_force` 下夹持力由 `--gripper-force`（0–255）决定，首次抓新物体请先用软物测试。
- 上述 `OFF/ON` 恢复步骤属经验结论，根因（RTDE 寄存器被占用）未在控制柜侧进一步证实。
- 边界滑行只在 `hold_on_ik_reject=True` 时启用，单帧跳变 >120 mm 仍直接 `HOLD`。
