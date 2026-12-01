import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2

class LidarSubscriber(Node):
    def __init__(self):
        super().__init__('lidar_subscriber')
        # 创建订阅者：消息类型为 PointCloud2，话题名为 /rslidar_points，队列长度为 10
        self.subscription = self.create_subscription(
            PointCloud2,
            '/rslidar_points',
            self.listener_callback,
            10)
        self.subscription  # 防止被垃圾回收机制清理

    def listener_callback(self, msg):
        # 当接收到雷达数据时，打印出点云的宽度和高度信息
        self.get_logger().info(f'成功接收点云帧！该帧点云宽度: {msg.width}, 高度: {msg.height}')

def main(args=None):
    rclpy.init(args=args)
    lidar_subscriber = LidarSubscriber()
    
    # 保持节点运行，持续监听
    rclpy.spin(lidar_subscriber)
    
    # 退出时清理资源
    lidar_subscriber.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()