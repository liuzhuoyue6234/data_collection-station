# RoboSense Airy LiDAR ROS 2 Driver Setup

## 1. 简介 (Overview)
本项目为速腾聚创 (RoboSense) Airy 96 线激光雷达在 ROS 2 环境下的驱动包。该驱动已针对海量点云传输及实物机械臂部署进行了参数定制与底层通信优化，可直接输出供下游感知与规划算法使用的原始点云数据。

- **运行环境:** Ubuntu 24.04 + ROS 2 Jazzy
- **点云话题 (Topic):** `/LIDAR/POINTS`
- **坐标系 (Frame ID):** `lidar_chin_link`

## 2. 硬件与网络准备 (Network Configuration)
激光雷达通过 UDP 协议进行以太网通信，部署前请务必完成以下网络配置：

1. **配置静态 IP:** 雷达出厂默认 IP 为 `192.168.110.200`。请将机载电脑连接雷达的以太网卡 IPv4 地址手动设置为同网段（例如 `192.168.110.102`），子网掩码 `255.255.255.0`。
2. **解除防火墙拦截:** 为防止高频 UDP 数据包被系统安全策略拦截，请关闭机载电脑的 UFW 防火墙：
   ```bash
   sudo ufw disable
