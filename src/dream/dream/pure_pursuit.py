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
        self.global_path.clear()
        for wp in msg.waypoints:
            self.global_path.append((wp.x, wp.y, wp.yaw, wp.speed))
        self.path_drawn = False
        self.get_logger().info(f"Received global route with {len(self.global_path)} waypoints.")

    def odom_callback(self, msg: Odometry):
        self.current_pose  = msg.pose.pose
        self.current_speed = msg.twist.twist.linear.x

    def publish_stop(self):
        stop = CarlaEgoVehicleControl()
        stop.throttle   = 0.0
        stop.steer      = 0.0
        stop.brake      = 1.0
        stop.hand_brake = False
        stop.reverse    = False
        self.control_pub.publish(stop)
        self.timer.cancel()
        self.get_logger().info("Goal reached. Vehicle stopped.")

    def draw_global_path(self):
        for x, y, _, _ in self.global_path:
            loc = carla.Location(x=x, y=y, z=0.5)
            self.debug.draw_point(
                loc,
                size=0.05,
                color=carla.Color(0, 0, 255),
                life_time=0.0,
                persistent_lines=True
            )

    def draw_lookahead_point(self, lx, ly):
        loc = carla.Location(x=lx, y=ly, z=0.2)
        self.debug.draw_point(
            loc,
            size=0.15,
            color=carla.Color(255, 0, 0),
            life_time=0.1,
            persistent_lines=False
        )

    def get_lookahead_point(self, cx, cy, ld):
        closest_dist = float('inf')
        closest_idx = 0
        for i, (wx, wy, _, _) in enumerate(self.global_path):
            d = math.hypot(wx - cx, wy - cy)
            if d < closest_dist:
                closest_dist = d
                closest_idx = i
        for j in range(closest_idx, len(self.global_path)):
            wx, wy, _, _ = self.global_path[j]
            if math.hypot(wx - cx, wy - cy) >= ld:
                return wx, wy
        return self.global_path[-1][0], self.global_path[-1][1]

    def control_loop(self):
        if not self.global_path or self.current_pose is None:
            return
        if not self.path_drawn:
            self.draw_global_path()
            self.path_drawn = True

        # 동적 lookahead distance
        ld = max(self.min_ld, self.k_ld * self.current_speed)

        cx = self.current_pose.position.x
        cy = -self.current_pose.position.y
        cyaw = -math.atan2(
            2*(self.current_pose.orientation.w*self.current_pose.orientation.z +
               self.current_pose.orientation.x*self.current_pose.orientation.y),
            1-2*(self.current_pose.orientation.y**2 + self.current_pose.orientation.z**2)
        )
        lx, ly = self.get_lookahead_point(cx, cy, ld)
        self.draw_lookahead_point(lx, ly)

        # Pure Pursuit steering
        dx, dy = lx - cx, ly - cy
        heading = math.atan2(dy, dx)
        alpha = (heading - cyaw + math.pi) % (2*math.pi) - math.pi
        Ld = math.hypot(dx, dy)
        steer_angle = 0.0
        if Ld > 1e-6:
            steer_angle = math.atan2(2*self.wheelbase*math.sin(alpha), Ld)
        steer_cmd = max(-self.max_steer_rad, min(self.max_steer_rad, steer_angle)) / self.max_steer_rad

        # 목표 도착 여부 확인
        gx, gy, _, _ = self.global_path[-1]
        if math.hypot(gx - cx, gy - cy) < self.goal_tolerance:
            return self.publish_stop()

        # PID 속도 제어 (throttle/brake)
        idx = min(range(len(self.global_path)), key=lambda i: math.hypot(self.global_path[i][0]-cx, self.global_path[i][1]-cy))
        target_speed = self.global_path[min(idx, len(self.global_path)-1)][3]
        error = target_speed - self.current_speed
        self.integral_error += error * self.dt
        deriv = (error - self.prev_error) / self.dt
        self.prev_error = error

        raw_cmd = self.Kp * error + self.Ki * self.integral_error + self.Kd * deriv
        if raw_cmd >= 0:
            throttle = min(1.0, raw_cmd)
            brake = 0.0
        else:
            throttle = 0.0
            brake = min(0.8, -raw_cmd)

        cmd = CarlaEgoVehicleControl()
        cmd.throttle   = throttle
        cmd.steer      = steer_cmd
        cmd.brake      = brake
        cmd.hand_brake = False
        cmd.reverse    = False
        self.control_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = PurePursuit()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
