#!/usr/bin/env bash
# ==============================================================================
# Double-Hand (Lotus) 双手协同遥操一键启动脚本
# ==============================================================================

set -e

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${PROJECT_ROOT}"

echo "=================================================================="
echo "      🦾 Double-Hand (Lotus) 双手协同遥操控制启动器"
echo "=================================================================="

# 1. 自动赋权串口
echo "[1/3] 检查并配置 USB 串口读写权限..."
if compgen -G "/dev/ttyUSB*" > /dev/null; then
    sudo chmod 666 /dev/ttyUSB* 2>/dev/null || true
    echo "  ✅ 已更新 /dev/ttyUSB* 权限"
else
    echo "  ⚠️ 未发现 /dev/ttyUSB* 设备，若使用串口机械手请检查接线！"
fi

# 2. 列出当前插入的 USB 串口设备
echo -e "\n[2/3] 当前系统检测到的 USB 串口列表:"
if compgen -G "/dev/ttyUSB*" > /dev/null; then
    ls -l /dev/ttyUSB*
else
    echo "  (无 USB 串口)"
fi

# 3. 提示运行模式
echo -e "\n[3/3] 选择遥操通信链路模式:"
echo "------------------------------------------------------------------"
echo "  [1] UDP 无线网络直连模式 (teleop-udp.py，基于设备ID自动辨别左右手套)"
echo "  [2] UART 串口直连模式    (teleop-uart.py，基于物理串口区分左右手套)"
echo "  [3] Web UI 双手协同遥操作平台 (web_ui/app.py @ http://0.0.0.0:5000)"
echo "------------------------------------------------------------------"

read -p "请输入模式编号 (1/2/3, 默认 1): " proto_choice
proto_choice=${proto_choice:-1}

if [[ "$proto_choice" == "1" ]]; then
    SCRIPT_NAME="teleop-udp.py"
    echo -e "\n🚀 启动 UDP 无线网络遥操模式 (监听端口: 8080)..."
    python3 "${PROJECT_ROOT}/${SCRIPT_NAME}" "$@"
elif [[ "$proto_choice" == "2" ]]; then
    SCRIPT_NAME="teleop-uart.py"
    echo -e "\n🚀 启动 UART 串口直连遥操模式..."
    python3 "${PROJECT_ROOT}/${SCRIPT_NAME}" "$@"
elif [[ "$proto_choice" == "3" ]]; then
    echo -e "\n🌐 启动 Web UI 双手协同可视化遥操平台..."
    bash "${PROJECT_ROOT}/run_web_ui.sh"
else
    echo "❌ 无效选项，退出。"
    exit 1
fi
