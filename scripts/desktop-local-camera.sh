#!/usr/bin/env bash
# Desktop entry: initializes the existing environment, then starts PAUSED.
set -Ee -o pipefail
desktop_project="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
desktop_action="${1:-hardware}"

hold_terminal() {
    if [[ -t 0 ]]; then
        read -r -p '按回车关闭此终端窗口…' _desktop_reply || true
    fi
}

on_error() {
    local desktop_status="$1"
    trap - ERR
    echo "启动未完成（退出码 ${desktop_status}）。请保留上方错误信息。" >&2
    hold_terminal
    exit "$desktop_status"
}
trap 'on_error "$?"' ERR

if [[ "$desktop_action" != hardware && "$desktop_action" != --check ]]; then
    echo '用法：desktop-local-camera.sh [--check]（默认启动本地窗口，保持PAUSED）' >&2
    exit 2
fi

cd "$desktop_project"
if [[ "$desktop_action" == hardware ]]; then
    if [[ -z "${DISPLAY:-}" ]]; then
        echo '请从服务器桌面双击图标，或在服务器桌面终端启动；当前没有图形会话 DISPLAY。' >&2
        hold_terminal
        exit 2
    fi
    mkdir -p .runtime
    exec 9>.runtime/desktop-local-camera.lock
    if ! flock -n 9; then
        echo '桌面启动器已经在运行，请使用已打开的终端与相机窗口。'
        hold_terminal
        exit 0
    fi
    if pgrep -u "$(id -u)" -f '[p]ython[^[:space:]]*[[:space:]].*teleop_v2[.]py([[:space:]]|$)' >/dev/null; then
        echo '检测到已有 teleop_v2 程序，请先在原终端输入 q 回车并等待退出，再双击本图标。'
        echo '启动器不会结束旧程序，也不会重复打开相机或机器人连接。'
        hold_terminal
        exit 0
    fi
fi

if [[ -f "$desktop_project/scripts/activate-jj.sh" ]]; then
    source "$desktop_project/scripts/activate-jj.sh"
else
    # Extracted release: the host supplies ROS and UR3_RELEASE_PYTHON.
    if [[ -f "$desktop_project/config/jj-ur3.env" ]]; then
        source "$desktop_project/config/jj-ur3.env"
    fi
    source /opt/ros/jazzy/setup.bash
    export ROS_DOMAIN_ID="${UR3_ROS_DOMAIN_ID:-73}"
fi
if [[ -f "$desktop_project/config/desktop-cameras.env" ]]; then
    source "$desktop_project/config/desktop-cameras.env"
fi
export UR3_VIEW=local
export UR3_CAMERA_MODE="${UR3_DESKTOP_CAMERA_MODE:-single}"
export UR3_CAMERA_0="${UR3_DESKTOP_CAMERA_0:-realsense:922612070843}"
if [[ -n "${UR3_DESKTOP_CAMERA_1:-}" ]]; then
    export UR3_CAMERA_1="$UR3_DESKTOP_CAMERA_1"
fi

if [[ "$desktop_action" == --check ]]; then
    bash "$desktop_project/scripts/start-teleop-release.sh" check
    exit 0
fi

echo 'UR3 本地相机与采集'
echo '请先在参数窗口填写设置；留空使用默认值。关闭参数窗口会取消，不打开设备。'
echo '启动后保持 PAUSED，不自动移动机械臂；r 回车开始遥操作，s 回车暂停，q 回车退出。'
echo '关闭相机预览窗口仅关闭预览，不停止机械臂。'
desktop_status=0
"${UR3_RELEASE_PYTHON:-$desktop_project/.runtime/smooth-trial-venv/bin/python}" \
    "$desktop_project/scripts/configure-desktop-teleop.py" || desktop_status=$?
echo "程序已退出（退出码 ${desktop_status}）。"
hold_terminal
exit "$desktop_status"
