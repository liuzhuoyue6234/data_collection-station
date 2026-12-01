#!/usr/bin/env bash
# 安装灵巧手串口固定名规则：sudo station/config/udev/install.sh
set -euo pipefail

if [ "$(id -u)" != 0 ]; then
    echo "需要 root：sudo $0"
    exit 1
fi

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
install -m 0644 "$HERE/99-station-hands.rules" /etc/udev/rules.d/99-station-hands.rules
udevadm control --reload-rules
udevadm trigger --subsystem-match=tty --action=add
udevadm settle

for name in hand_linker hand_inspire glove_left glove_right; do
    if [ -e "/dev/$name" ]; then
        echo "/dev/$name -> $(readlink -f "/dev/$name")"
    else
        echo "/dev/$name 不存在"
    fi
done
