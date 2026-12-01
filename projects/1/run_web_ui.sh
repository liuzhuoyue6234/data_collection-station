#!/usr/bin/env bash
# ==============================================================================
# Double-Hand (Lotus) 双手异构灵巧手协同 Web 遥操作系统启动脚本
# ==============================================================================

set -e

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${PROJECT_ROOT}"

echo "=================================================================="
echo "   🦾 Double-Hand (Lotus) 双手异构灵巧手 Web-UI 控制平台"
echo "=================================================================="

# 1. 自动赋权 USB 串口
if compgen -G "/dev/ttyUSB*" > /dev/null; then
    sudo -n chmod 666 /dev/ttyUSB* 2>/dev/null || chmod 666 /dev/ttyUSB* 2>/dev/null || true
    echo "  ✅ 已更新 /dev/ttyUSB* 权限"
fi

# 2. 检查 ROS 2 环境
if [ -f "/opt/ros/jazzy/setup.bash" ]; then
    source /opt/ros/jazzy/setup.bash
    echo "  ✅ 已加载 ROS 2 Jazzy 环境"
fi

if [ -f "${PROJECT_ROOT}/linker-hand/linker_hand_ros2_sdk/install/setup.bash" ]; then
    source "${PROJECT_ROOT}/linker-hand/linker_hand_ros2_sdk/install/setup.bash"
    echo "  ✅ 已加载 Linker Hand SDK 驱动环境"
fi

# 3. 清理残留环境变量与释放占用端口
unset WERKZEUG_RUN_MAIN WERKZEUG_SERVER_FD

# 4. 启动 Flask Web UI
echo -e "\n🌐 Web UI 服务正在启动..."
echo "👉 请在浏览器中打开: http://localhost:5000 或 http://0.0.0.0:5000"
echo "=================================================================="

python3 "${PROJECT_ROOT}/web_ui/app.py" "$@"
