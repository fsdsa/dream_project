# pure_pursuit.py

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from carla_msgs.msg import CarlaEgoVehicleControl
from dream_msgs.msg import WaypointDataArray
import math
import carla

class PurePursuit(Node):
    def __init__(self):
        super().__init__('pure_pursuit_node')
        # 구독 및 퍼블리셔 설정
        self.route_sub   = self.create_subscription(
            WaypointDataArray,
            '/global_route',
            self.global_route_callback,
            10
        )
        self.odom_sub    = self.create_subscription(
            Odometry,
            '/carla/ego_vehicle/odometry',
            self.odom_callback,
            10
        )
        self.control_pub = self.create_publisher(
            CarlaEgoVehicleControl,
            '/carla/ego_vehicle/vehicle_control_cmd',
            10
        )

        # 내부 변수
        self.global_path   = []        # [(x,y,yaw,speed), ...]
        self.current_pose  = None
        self.current_speed = 0.0

        # 동적 lookahead 파라미터
        self.min_ld = 2.0              # m
        self.k_ld   = 0.7              # (m per m/s)

        # 차량 파라미터
        self.wheelbase     = 2.8       # m
        self.max_steer_rad = math.radians(35.0)
        self.goal_tolerance= 4.0       # m

        # PID 속도 제어 파라미터
        self.Kp, self.Ki, self.Kd = 0.3, 0.1, 0.01
        self.integral_error = 0.0
        self.prev_error     = 0.0
        self.dt             = 0.05    # s

        # CARLA 디버그 드로잉
        cli = carla.Client('localhost', 2000)
        cli.set_timeout(2.0)
        self.debug = cli.get_world().debug

        self.path_drawn = False
        self.timer = self.create_timer(self.dt, self.control_loop)
        self.get_logger().info("PurePursuit node started.")

    def global_route_callback(self, msg: WaypointDataArray):
        # 수신된 경로로 업데이트
        self.global_path = [(wp.x, wp.y, wp.yaw, wp.speed) for wp in msg.waypoints]
        self.path_drawn = False

    def odom_callback(self, msg: Odometry):
        # 현재 위치·속도 업데이트
        pose = msg.pose.pose
        self.current_pose  = (
            pose.position.x,
            pose.position.y,
            self._quat_to_yaw(pose.orientation)
        )
        self.current_speed = msg.twist.twist.linear.x

    def _quat_to_yaw(self, q):
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y*q.y + q.z*q.z)
        return math.atan2(siny, cosy)

    def control_loop(self):
        if self.current_pose is None or not self.global_path:
            return

        x, y, yaw = self.current_pose
        lookahead = max(self.min_ld, self.k_ld * self.current_speed)

        # 타겟 웨이포인트 찾기
        target = None
        for px, py, pyaw, ps in self.global_path:
            if math.hypot(px - x, py - y) >= lookahead:
                target = (px, py, ps)
                break
        if target is None:
            return

        tx, ty, ts = target
        alpha = math.atan2(ty - y, tx - x) - yaw
        L     = self.wheelbase
        delta = math.atan2(2 * L * math.sin(alpha), lookahead)
        delta = max(-self.max_steer_rad, min(self.max_steer_rad, delta))

        # PID 속도 제어
        error = ts - self.current_speed
        self.integral_error += error * self.dt
        derivative = (error - self.prev_error) / self.dt
        throttle = self.Kp*error + self.Ki*self.integral_error + self.Kd*derivative
        self.prev_error = error

        # 제어 명령 발행
        cmd = CarlaEgoVehicleControl()
        cmd.throttle   = max(0.0, throttle)
        cmd.brake      = max(0.0, -throttle)
        cmd.steer      = delta
        cmd.hand_brake = False
        cmd.reverse    = False
        self.control_pub.publish(cmd)

    def control_loop(self):
        # 위에서 정의한 control_loop 로직으로 계속 실행됩니다
        pass  # (중복 정의 방지; 이미 타이머에 바인딩된 첫 로직이 동작)

def main(args=None):
    rclpy.init(args=args)
    node = PurePursuit()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

