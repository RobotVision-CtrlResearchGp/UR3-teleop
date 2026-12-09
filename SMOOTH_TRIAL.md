# 独立平滑控制试验

新入口是 `teleop_smooth_trial.py`。原 `teleop_unified.py`、`UR_Robot.py`、
`real/guarded_teach.py`、原启动脚本、配置及示教数据均保留，没有覆盖。
68 个原控制/配置文件的 SHA256 保存在 `.runtime/smooth-trial/baseline-manifest.json`。

## 试验参数

| 项目 | 原示教入口 | 新试验默认值 |
|---|---|---|
| 目标生成周期 | 10 Hz，回调节流 | 125 Hz，8 ms 独立循环设计 |
| servoj 的 t | 0.1 s | 0.008 s |
| lookahead | 0.2 s | 0.2 s，保留 |
| gain | 150 | 150，保留 |
| 目标速度限制 | 0.1 rad/s | 0.1 rad/s，保留 |
| 目标加速度限制 | 未完整实现 | 0.3 rad/s²，新试验值 |
| 目标 jerk 限制 | 未完整实现 | 1 rad/s³，新试验值 |
| Touch 位移比例 | 当前入口 1 | 1，保留连续相对关节映射 |
| 本地记录频率 | 随控制更新 | live 记录10 Hz，后台写盘 |
| 通信 | 逐条 URScript 经30002提交 | 硬件模式使用 ur_rtde 的控制柜端常驻脚本 |

Ruckig 生成连续、受速度/加速度/jerk 约束的关节轨迹；相机和夹爪 I/O 不进入新试验。
这是独立的**机械臂运动试验**，不替代原来的图像/夹爪数据采集功能。
ROS接收、轨迹/伺服循环、文件写入分开；ROS回调只更新最新输入。

目标速度/加速度/jerk 上限属于生成轨迹，不是物理关节的认证上限。
硬件模式用控制器反馈的速度缩放乘积减慢规划时钟，不对0缩放自动恢复。
实时Linux、网络、控制器实际执行、速度缩放变化时的物理动态尚未通过本试验验证。
`servoJ` 的 speed/acceleration 参数在SDK中标为未使用，因此限制由轨迹生成器执行，
不是依靠这两个参数约束实体运动。

原有0.08 rad跟踪差、0.30 s数据新鲜度、最多30 s单轮检查保留；没有扩大这些门限。
新默认实际运行10 s；控制周期额外延迟超过16 ms时结束，不补发追赶。
控制柜端20 Hz watchdog 是新试验的通信诊断设置，并非已验证的物理停止时间。
停止路径只提交软件停止/结束本文件上传的脚本，不自动重连、重启或回放历史动作。

## 运行环境与默认离线试算

只在新环境安装了 `ruckig==0.12.2`、`ur_rtde==1.6.2`，原 `.venv` 和依赖文件未修改。
新环境位于 `.runtime/smooth-trial-venv`，复用系统已有软件，不使用root。

```bash
cd /home/jj/projects/UR3-teleop
# 默认模式是offline：合成阶跃/反向输入，不连接任何设备。
.runtime/smooth-trial-venv/bin/python teleop_smooth_trial.py

# 用已有示教目录的第一段目标做离线试算；不会回放到实体。
.runtime/smooth-trial-venv/bin/python teleop_smooth_trial.py \
  --episode data/2026-11-24_19-01-34/0 --segment-index 0

# 原文件与基线校验：
.runtime/smooth-trial-venv/bin/python teleop_smooth_trial.py --check-originals

# 新文件的离线回归：
.runtime/smooth-trial-venv/bin/python scripts/check-smooth-trial.py
```

`--episode`只允许offline。它使用录制的后处理目标作为输入，每次只取一个按时间间隙分出的片段，
不把中途暂停/重新摆位连接成轨迹。只使用当前时间以前的记录，未利用未来样本。
它不能重建已经被覆盖的早期Touch中立位，也不能证明真机跟随效果。
离线结果按8 ms虚拟时间网格写入CSV；这不是对宿主机125 Hz实时调度的测量。

所有输出写入 `.runtime/smooth-trial/runs/<时间>/`：
`parameters.json`保留参数、脚本指纹和库版本，`result.json`保留离线指标，
`candidate_125hz.csv`保留每个生成点。离线轨迹还会在原记录结束后延长2秒观察收敛。

如需在新服务器恢复独立环境：

```bash
python3 -m venv --system-site-packages .runtime/smooth-trial-venv
.runtime/smooth-trial-venv/bin/python -m pip install -r requirements-smooth-trial.txt
```

## 只读观察模式

```bash
cd /home/jj/projects/UR3-teleop
source scripts/activate-jj.sh
.runtime/smooth-trial-venv/bin/python teleop_smooth_trial.py --mode shadow
```

需要现有ROS话题 `/phantom/phantom/joint_states` 和 `/ur3/actual_joint_states` 有新鲜数据。
输入 `r` 后按回车，建立当前中立位，计算并保存候选目标；输入 `s` 或 `q` 后回车停止。
shadow只订阅ROS和写本地CSV，不创建UR控制连接、不向运动话题发布目标、不接管Isaac。
它不证明实际运动效果，可以与原控制程序同时观察，但不得把候选位置当实际位置。

## 有现场操作员时的真机试验入口

**本次没有执行以下模式；软件/离线测试不等于真机就绪。**
现场操作员需要核对工作区、独立停止手段和机械臂状态，退出旧遥操作控制节点后，
保留独立的Touch/实际关节反馈来源，才能进行一次有边界的尝试。
本文件不自动结束旧控制器，也不发送回零、夹爪、解锁、上电或保护停恢复命令。

```bash
cd /home/jj/projects/UR3-teleop
source scripts/activate-jj.sh
.runtime/smooth-trial-venv/bin/python teleop_smooth_trial.py \
  --mode hardware --duration-s 10
```

启动后先等待；只有现场终端输入`r`并回车才开始预检并上传RTDE控制脚本。
此上传会改变控制柜当前运行程序；硬件模式需有真实交互终端，不接受管道自动输入。
存在旧`teleop_and_record_node`、已有程序运行、反馈陈旧、起始非静止等情况会拒绝开始。
当前预检针对本项目此前观察到的CB3/PolyScope3.15；库的实际上传兼容性仍需现场确认。
程序未执行时不打开SDK控制连接，首次目标从实测姿态逐渐生成，不自动Home。
输入`s`/`q`再回车或Ctrl+C结束；任何数据、通信或跟踪异常均结束本次尝试，不自动继续。
失败调用也可能已发送部分数据，所以只要尝试过servoJ，退出就尝试一次软件servoStop。
软件停止返回、SDK watchdog配置成功都不能单独证明实体停稳。

后续调试先查看`live_result.json`中的周期和异常，以及独立真机反馈，
不能仅看“候选曲线平滑”就认为实体动作已经改善。

## 实现依据

- [UR ServoJ：CB3默认8 ms周期](https://www.universal-robots.com/articles/ur/programming/servoj-command/)
- [UR实时接口说明](https://www.universal-robots.com/articles/ur/interface-communication/remote-control-via-tcpip/)
- [Ruckig在线轨迹生成](https://docs.ruckig.com/tutorial.html)
- [SDU ur_rtde项目与CB3支持范围](https://gitlab.com/sdurobotics/ur_rtde)

这两项库是第三方项目；新试验文件也不是UR官方程序。
