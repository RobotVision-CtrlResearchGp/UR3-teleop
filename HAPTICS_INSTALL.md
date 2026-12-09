# OpenHaptics / Touch 安装记录

主机：Ubuntu 24.04 x86_64；项目内隔离安装，不调用厂商全局安装脚本。

## 下载来源

- SDK 3.4：https://s3.amazonaws.com/dl.3dsystems.com/binaries/support/downloads/KB+Files/Open+Haptics/openhaptics_3.4-0-developer-edition-amd64.tar.gz
- Touch Driver 2022.04.04：https://s3.amazonaws.com/dl.3dsystems.com/binaries/Sensable/Linux/TouchDriver2022_04_04.tgz
- Ubuntu libncurses5：https://security.ubuntu.com/ubuntu/pool/universe/n/ncurses/libncurses5_6.3-2ubuntu0.3_amd64.deb
- Ubuntu libtinfo5：https://security.ubuntu.com/ubuntu/pool/universe/n/ncurses/libtinfo5_6.3-2ubuntu0.3_amd64.deb

这两个 Ubuntu 22.04 包只解包作为项目私有 ABI 兼容库，未通过 dpkg 安装，也未添加旧版本 apt 源。
官方包校验页面：https://packages.ubuntu.com/jammy/amd64/libncurses5/download 和 https://packages.ubuntu.com/jammy/amd64/libtinfo5/download。

## 验证结果

- omni_description、omni_msgs、omni_common 三包构建通过。
- ROS 2 可发现 omni_common/omni_state。
- omni_state、Touch_Setup、Touch_Diagnostic 以及 libHD 的动态依赖全部可解析。
- Python 环境和 omni_msgs 序列化检查通过。
- 初次安装时未接入设备；2026-11-22 已识别 `2988:0302` USB Touch，并接入主机现有驱动发布的实时关节流。现有驱动运行在 ROS domain 0，通过本项目的关节/按键单向中继接入 Isaac domain 73；详见 `isaac/README.md`。本项目私有厂商配置目录没有改动，没有重新启动或替换现有驱动；未验证双向力反馈。
- 已保留原始软件包及其中的文档/许可；未更改厂商二进制。

详细操作见 UBUNTU24_SETUP.md。

## 2026-11-25：断连后旧输入重复发布修复

跨夜运行的采样驱动日志出现 `HD_COMM_ERROR`，随后六关节输入不再变化，
但原ROS发布线程仍每轮调用 `now()`，将缓存值伪装成新鲜输入。今天最初的三个采集回合
（418、282、282帧）存在这一现象；文件保留，诊断写入该会话的 `input_validation.json`。
之前仅凭话题频率和图像保存数量判断输入健康不充分，已改为同时验证硬件采样进展与实际手柄运动。

`omni_state.cpp` 现在只在成功的SDK设备读取后更新完整采样快照，记录主机侧采样完成时间。
关节、位姿、状态和按钮消息使用该时间，不在发布循环重写时间戳；HD错误立即将快照标为无效，
没有有效样本或采样超过已有0.30秒预算则不发布。静止但仍正常采样的手柄继续有效，
不会因用户没有移动而判为断连。快照复制用短临界区保护，首次有效样本也发送当前按钮状态。
首次力输出初始化为零；未新增力反馈控制。

采样缓存的离线回归：`python -B scripts/check-touch-sampling.py`。
本次重新构建并重启了Touch服务，用户在机械臂暂停时完成放回底座及手柄移动，
已观测到六轴变化和三维位移恢复；恢复不自动启动真机跟随。
未进行实体拔插故障注入或实际停止时间测量，SDK无错误但内部返回旧值的情况也不由此得到排除。
