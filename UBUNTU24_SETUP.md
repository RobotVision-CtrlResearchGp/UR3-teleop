# Ubuntu 24.04 隔离环境

配置对象：RobotVision-CtrlResearchGp/UR3-teleop，分支 smooth_servoj。
上游源码提交：563879a83659cfd5323a6cff4dc803080fd3b2ac。

## 环境布局

- Ubuntu 24.04 x86_64 / Python 3.12 / ROS 2 Jazzy。
- `.venv/`：项目独占 Python 依赖，不写入系统 Python，不依赖 Conda。
- `/opt/ros/jazzy`：复用本机已有 ROS 运行时，仅在激活脚本中载入。
- `.runtime/ros/{build,install,log}`：独立构建及日志，不使用上游提交的 Python 3.10、Humble 产物。
- 默认 ROS_DOMAIN_ID=73，减少与其他 ROS 项目发现冲突。可通过 UR3_ROS_DOMAIN_ID 覆盖；这是通信域隔离，不是安全沙箱。
- 不修改 `.bashrc`，不安装系统包，不改设备权限。`deactivate` 仅退出 Python 环境；完整退出包括 ROS 的环境变量请关闭当前终端。
- 依赖约束见 requirements-ubuntu24.txt；安装成功后 requirements-ubuntu24.lock.txt 固定实际解析版本。
- Orbbec 2.1.1 在 Python 3.12 要求 NumPy >=2.1，采用 NumPy 2.2.6 并在本环境重新生成 ROS 消息。

## 激活和检查

```bash
cd /home/jj/projects/UR3-teleop
source scripts/activate.sh
python scripts/check-env.py
bash scripts/teleop.sh --help
python -m pip check
```

以上检查不连接机器人。新建同配置环境运行 `bash scripts/setup-ubuntu24.sh`。
新机器需先安装 ROS 2 Jazzy、Python 3.12 venv、CMake、编译器和 Python 开发头文件。不要运行上游面向 Humble/Conda 的 setup.sh。

## 重新构建消息

```bash
bash scripts/build-ros.sh
source scripts/activate.sh
```

默认仅编译 omni_msgs、omni_description。不会扫描上游 build/install 目录。

## Geomagic Touch 驱动：已隔离安装

已安装 OpenHaptics 3.4 和 TouchDriver2022_04_04 到 `.runtime/haptics/`，并成功编译 omni_common/omni_state。
这是在 Ubuntu 24.04 上完成的编译和动态链接验证，尚未验证硬件兼容性。

- SDK 头文件和库：`.runtime/haptics/{include,lib}`。
- 厂商工具：`.runtime/haptics/bin/{Touch_Setup,Touch_Diagnostic}`。
- GTDD_HOME 配置：`.runtime/haptics/config`。
- 旧版 ncurses/tinfo ABI 5：`.runtime/haptics/compat`，只在激活后载入，不替换 Ubuntu 24.04 系统库。
- SDK 原始资源：`.runtime/vendor/openhaptics_3.4-0-developer-edition-amd64`。
- 无系统目录写入、无全局 chmod、无重启、无 .bashrc 修改。

已下载文件和 SHA256 记录见 `.runtime/vendor/SHA256SUMS`；Ubuntu 兼容包校验值已与官方包下载页核对。
厂商驱动包与 SDK 来自 3D Systems 官方存储，下载地址记录在 HAPTICS_INSTALL.md。
同机重新部署已解包文件可运行 `bash scripts/install-haptics-local.sh`。

```bash
source scripts/activate.sh
bash scripts/build-ros.sh --with-haptics
ros2 pkg executables omni_common
```

在有桌面显示和设备访问权限的本机终端，接入并通电 Touch 后先配置及校准：

```bash
source scripts/activate.sh
Touch_Setup
Touch_Diagnostic
# 完成设备配置后启动 ROS 节点：
ros2 launch omni_common omni_state.launch.py
```

当前会话未发现可见的 /dev/ttyACM* 或 /dev/ttyUSB*，未启动厂商 GUI、未执行设备校准。
USB 设备访问权限需按实际设备由管理员配置 dialout/udev；避免 chmod 777。
以太网型号需按厂商文档配置设备网络。配置设备名应与启动参数 device_name 一致，默认 Default Device。

## 实机使用

完成触觉驱动、设备校准和网络配置后，在另一个终端运行：

```bash
cd /home/jj/projects/UR3-teleop
bash scripts/teleop.sh --cameras 0
# 带相机：bash scripts/teleop.sh --cameras 2
```

teleop_unified.py 中机器人 IP 仍为上游的 192.168.1.120；运行前需核对实际机器人地址和 home_position_deg。
运行程序会初始化机械臂和夹爪；本次仅做离线验证，未执行实机控制。
数据默认保存到本项目 data/，可用 --save-path 覆盖。
RealSense/Orbbec SDK 的 Python 导入成功不代表 USB 相机实测完成；设备接入后仍需相应 udev 权限和采集验证。
旧的 real/run_realsense.py 是额外工具，需要 torch/open3d；主程序无需这两个大型依赖，本环境未安装。

## Isaac Sim 仿真

当前仿真入口为 `bash scripts/isaac-ur3.sh start`，详细说明见 [isaac/README.md](isaac/README.md)。不需要连接真实 UR3。
