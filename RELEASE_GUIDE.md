# 本地正式版使用流程（2.3.1）

提供本地参数输入窗口、本地相机预览与采集后端；浏览器操作页面未开发。
所有实体操作由现场操作员在终端发起；本文命令不会在交付时自动执行。

## 1. 打包与完整性

```bash
cd /home/jj/projects/UR3-teleop
PYTHONDONTWRITEBYTECODE=1 .runtime/smooth-trial-venv/bin/python \
  scripts/build-teleop-release.py --include-site-config
```

脚本从白名单复制源码到临时目录，对该副本运行测试、自检和校验后，
在 `.runtime/releases/` 生成带版本/时间戳的tar.gz与sha256文件。
不包含历史数据、Python环境、令牌、Git目录和私钥；不执行git提交、推送或GitHub发布。
`--include-site-config` 只适用于这套已记录标定的UR3/夹爪/Touch，不能当通用硬件标定。
包内标定文件的URDF路径改为相对路径，源文件不变。

解压后检查（`<发布目录>`替换为解压目录）：

```bash
python3 <发布目录>/scripts/verify-teleop-release.py <发布目录>
```

校验器严格检查整个解压目录：登记文件缺失、内容变化、额外文件、符号链接或异常清单都会失败。
请先校验原始解压副本，再安装环境或运行程序；`.venv`、`.runtime` 等运行输出也不自动豁免。
需要复核时使用新的原始解压副本，并同时核对压缩包外部的sha256文件。
这检查发布文件完整性，不证明硬件运动安全。发布包的 `validation/` 保存实际软件验证日志。

## 2. 环境和无设备自检

当前服务器已准备 `.runtime/smooth-trial-venv`，原环境不变。
新位置可以新建独立环境，ROS2 Jazzy由系统提供：

```bash
python3 -m venv --system-site-packages .venv-release
.venv-release/bin/python -m pip install -r requirements-release.txt
export UR3_RELEASE_PYTHON="$PWD/.venv-release/bin/python"
bash scripts/start-teleop-release.sh selftest
```

默认启动脚本不带子命令也只做selftest，不连接任何设备。
环境安装和相机驱动/Touch驱动的部署不包含在tar.gz中；不自动安装/启动系统服务。

## 3. 选择单或双视角

在已经配置ROS Jazzy和Touch的现场终端，复制 `config/teleop-release.env.example` 到本地文件，
填写序列号后source。原 `config/jj-ur3.env` 不会被本启动脚本改动或覆盖。

```bash
source /opt/ros/jazzy/setup.bash
source config/my-teleop-release.env
# 当前已知camera_0为realsense:922612070843；camera_1可暂时为空。
export UR3_CAMERA_MODE=auto
bash scripts/start-teleop-release.sh check
```

- `auto`：按已配置的camera_0/camera_1选择一路或两路，单视角完全允许。
- `single`：只使用camera_0，忽略已配置的camera_1。
- `dual`：同时使用camera_0/camera_1，要求两台不同RealSense；缺失时提示配置错误。

`check`只检查和打印启动参数，不打开相机、不上传RTDE脚本。
单/双视角切换通过退出进程、修改模式后重启完成，不在运动中切USB流。
启动脚本显式保留最近现场使用的1.4rad/s、20rad/s²、250rad/s³、lookahead0.03、gain700；
它们是候选轨迹约束，不是已认证的物理限制。先用check核对，可在末尾传CLI选项覆盖。

## 4. 现场运行顺序

### 服务器桌面本地窗口（无需浏览器和令牌）

本机桌面提供“UR3 本地相机与采集”图标，双击会打开操作终端和本地预览，保持PAUSED。
双击后先显示参数窗口，点击“应用参数并启动（PAUSED）”才初始化设备。
本机相机用途保存在`config/desktop-cameras.env`：默认双视角，左侧camera_0为场景D435（922612070843），
右侧camera_1为腕部D435I（239722071238）。两路序列号同时写入本轮相机元数据。
仅用场景视角时可将该文件的默认模式改为single；原`config/jj-ur3.env`保留不变。
启动器自动source本项目ROS环境，检测已有teleop_v2实例，重复点击不会另开设备连接。
重新安装图标可运行`python3 scripts/install-desktop-launcher.py`（仅安装，不启动设备）。
`bash scripts/desktop-local-camera.sh --check`仅核对参数，不启动窗口或设备。

### 参数窗口：留空用默认值

参数分为三页：

- 常用参数：每轮持续时间、夹爪力度、夹爪开合速度、关节目标速度上限。
- 手柄映射：慢动作XY倍率、快动作XY倍率、Z轴倍率。
- 高级控制：目标加速度、jerk、ServoJ前瞻时间和跟踪增益。

每项旁边显示默认值、单位和说明。输入框为空或只有空格时使用默认值，0不会当成留空；
默认每轮30秒、夹爪力度20、夹爪速度50，其他值保留最近现场配置。
每轮持续时间允许大于0、最多90秒；填写90即运行至90秒后暂停，留空仍用30秒。
夹爪力度是0–255原始档位，不是牛顿或Touch力反馈。
默认值集中在`teleop_v2/launch_parameters.py`，启动脚本与窗口共用，原CLI的离线默认值不变。

“仅检查参数”只校验和显示有效设置，不打开设备；非法范围、非整数力度/增益、NaN/Inf和
慢动作倍率大于快动作倍率均会拦截，并指出需要修改的输入框。
“清空输入，用默认值”可重置本次填写；“取消”、Esc和关闭参数窗口均取消，不启动设备。
参数只影响本次启动，不保存成下次默认值、不改原配置文件。运行中调整需q退出后重新双击设置。
相机模式可在参数页选择单视角（场景）、双视角或自动，序列号来自当前配置，界面不猜测设备身份。
点击启动只进入PAUSED，r/s/q仍通过操作终端使用；不会因填写参数自动移动机械臂。

在已运行的遥操作终端先用`q`退出，等待相机/夹爪清理完成。
从**服务器桌面中的终端**启动（该终端应已有DISPLAY；不要随意猜测其他桌面的DISPLAY值）：

```bash
UR3_VIEW=local UR3_CAMERA_MODE=single UR3_CAMERA_0=realsense:922612070843 \
  bash scripts/start-teleop-release.sh hardware
```

双相机可填好`UR3_CAMERA_1`后将camera-mode改为dual。
本地窗口复用同一CameraHub，不另外打开相机；显示单/双路彩色画面、运行/采集状态与关节数据。
后台采样经有界本地IPC传给独立Tk显示进程，没有HTTP、视频编码或串流端口。
本地窗口是只读预览，关闭窗口/Esc只关闭预览，**不停止机器人**；运动仍用终端`s`暂停。
初始PAUSED且尚无实时关节反馈时，关节栏显示等待，不会为预览自动上传控制脚本。
离开终端、没有图形会话、Tk缺失或显示权限不匹配时将提示错误，不自动切换显示会话。
Tk由系统`python3-tk`提供，Pillow已列在发布依赖中。

`UR3_VIEW=api`（启动脚本默认）保留后端；`both`同时开本地窗口与后端；`none`都不开。
上述选择也可先运行check查看参数，不启动设备。

### 运动与采集

在现场核对工作区、相机/Touch/独立停止手段和机械臂状态后，由操作员运行：

```bash
bash scripts/start-teleop-release.sh hardware
```

1. 先启动相机/只读输入，保持PAUSED。本地模式弹出窗口；启用API时才显示地址并生成run/api-token。
2. `p`查看姿态和输入状态。若要准备位，先`g`查看目标并核对路径，再显式`g yes`。
3. 将Touch放在合适位置，`r`建立本轮锚点并开始运动；默认同时采集当前所有视角与机器人数据。
4. `s`暂停；`q`退出，不自动回零/激活夹爪。故障保持FAULT，不自动恢复。
5. 退出后确认summary无fault/stop_errors/cleanup_errors及未写出数据，再检查结果。

本地参数窗口与只读预览配合终端完成采集。API的capture_start/stop可由后续界面或本地程序使用，
需要手动采集开关时加`--manual-capture`；接口细节见BACKEND_API.md。
准备位停止返回False或异常将锁存stop_unconfirmed，普通k和r不能绕过；
现场确认物理静止后才进行已有的显式恢复流程。软件确认不代替实体停稳观察。

## 5. 画面与数据一起导出

单视角和双视角都支持；导出只读已有文件，不访问设备，也不上传到外部服务：

```bash
.runtime/smooth-trial-venv/bin/python scripts/export-teleop-session.py \
  .runtime/rewrite-v2/runs/<本次运行>/episode_0 \
  .runtime/exports/<本次运行>-episode0.tar.gz
```

包内含telemetry、episode元数据、会话summary、所有被引用的彩色/深度NPY和哈希清单。
缺少summary（会话尚未结束）、图像缺失/格式错误、相机集合中途变化或引用越界均拒绝导出。
可选`--require-dual`用于只接受双视角数据的下游任务；默认接受单视角。

## 6. 待现场验收

本版软件验证不替代物理试验。后续由现场操作员验证单/双实体相机、
准备位成功/中止的停止反馈、重复30秒采集，以及与旧版同动作的顺滑度对照。
RTDE脚本停止和夹爪偶发串口错误的历史记录继续保留，未作为已解决事项。
