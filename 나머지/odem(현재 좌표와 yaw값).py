import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
import math

class PosePrinter(Node):
    def __init__(self):
        super().__init__('pose_printer')
        self.subscription = self.create_subscription(
            Odometry,
            '/carla/ego_vehicle/odometry',
            self.odom_callback,
            10)
        self.subscription  # prevent unused variable warning

    def odom_callback(self, msg):
        # x, y 좌표 추출
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y

        # 쿼터니언을 사용해 yaw(회전각) 계산 (라디안)
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        # 원하는 경우, yaw를 도(degree)로 변환할 수 있음
        yaw_deg = math.degrees(yaw)

        # x, y, yaw 값만 출력
        self.get_logger().info(f"x: {x:.2f}, y: {y:.2f}, yaw: {yaw_deg:.2f}°")

def main(args=None):
    rclpy.init(args=args)
    node = PosePrinter()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

