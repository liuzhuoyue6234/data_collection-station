#!/usr/bin/env bash
# 数据采集系统唯一入口：启动后端（API :8790）→ 启动控制面板（:8791）→ 打开浏览器和 Foxglove Studio。
# 后端自己 source ROS 和各工作空间（列表在 station/config/station.yaml），这里不用 source。
# Ctrl+C 退出时后端会停止它拉起的全部服务；加 --keep-services 则保留，下次启动时接管。
#
# 用法：./station.sh [--no-browser] [--no-foxglove] [--keep-services]
set -eo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$ROOT"
PY="$ROOT/.venv/bin/python"

OPEN_BROWSER=1
OPEN_FOXGLOVE=1
BACKEND_ARGS=()
for arg in "$@"; do
    case "$arg" in
        --no-browser) OPEN_BROWSER=0 ;;
        --no-foxglove) OPEN_FOXGLOVE=0 ;;
        *) BACKEND_ARGS+=("$arg") ;;
    esac
done

if [ ! -x "$PY" ]; then
    echo "缺少 Python 环境 .venv，先执行："
    echo "  python3 -m venv --system-site-packages .venv && .venv/bin/pip install -r station/requirements.txt"
    exit 1
fi

read -r API_PORT UI_PORT < <("$PY" -c "
from station.core.config import Config
c = Config()
print(c.get('api.port', 8790), c.get('ui.port', 8791))")
API="http://127.0.0.1:${API_PORT}"
UI="http://127.0.0.1:${UI_PORT}"

up() { curl -s --noproxy '*' -o /dev/null --max-time 1 "$1"; }

if up "$API/api/status"; then
    echo "station 后端已经在运行（$API）。控制面板：$UI"
    [ "$OPEN_BROWSER" = 1 ] && (xdg-open "$UI" >/dev/null 2>&1 &)
    exit 0
fi

BACKEND_PID=""
UI_PID=""
cleanup() {
    trap - INT TERM
    echo
    echo "正在退出 station（后端会先停止各服务，可能要十几秒）…"
    [ -n "$UI_PID" ] && kill -INT "$UI_PID" 2>/dev/null || true
    [ -n "$BACKEND_PID" ] && kill -INT "$BACKEND_PID" 2>/dev/null || true
    [ -n "$BACKEND_PID" ] && wait "$BACKEND_PID" 2>/dev/null || true
    [ -n "$UI_PID" ] && wait "$UI_PID" 2>/dev/null || true
    echo "station 已退出。"
}
trap cleanup INT TERM

"$PY" -m station "${BACKEND_ARGS[@]}" &
BACKEND_PID=$!

for _ in $(seq 1 120); do
    up "$API/api/status" && break
    if ! kill -0 "$BACKEND_PID" 2>/dev/null; then
        echo "后端启动失败，看上面的错误输出。"
        exit 1
    fi
    sleep 0.5
done

"$PY" -m station.ui &
UI_PID=$!
for _ in $(seq 1 60); do
    up "$UI" && break
    sleep 0.5
done

echo "控制面板：$UI    API 文档：$API/docs"
[ "$OPEN_BROWSER" = 1 ] && (xdg-open "$UI" >/dev/null 2>&1 &)

if [ "$OPEN_FOXGLOVE" = 1 ] && command -v foxglove-studio >/dev/null; then
    if ! pgrep -x foxglove-studio >/dev/null; then
        # 独立会话启动：station 退出时 Foxglove 不跟着关。
        setsid foxglove-studio >/dev/null 2>&1 < /dev/null &
        echo "已打开 Foxglove Studio（首次使用请导入 station/config/foxglove/station_layout.json）"
    fi
fi

wait "$BACKEND_PID" || true
cleanup
