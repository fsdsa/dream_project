import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2

class LidarRepublisher(Node):
    def __init__(self):
        super().__init__('lidar_republisher')
        # 원래의 LiDAR 데이터를 구독합니다.
        self.subscription = self.create_subscription(
            PointCloud2,
            '/carla/ego_vehicle/lidar',
            self.listener_callback,
            10)
        # 재게시를 위한 publisher 생성 (예: /lidar_points)
        self.publisher = self.create_publisher(PointCloud2, 'lidar_points', 10)

    def listener_callback(self, msg):
        # rviz에서 올바르게 표시하기 위해, 프레임 id를 설정합니다.
        msg.header.frame_id = "map"  # 또는 rviz에서 사용 중인 프레임명
        # 재게시합니다.
        self.publisher.publish(msg)
        self.get_logger().info('Republished LiDAR data on topic "lidar_points"')

def main(args=None):
    rclpy.init(args=args)
    node = LidarRepublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

