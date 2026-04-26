import rclpy
from rclpy.node import Node
from std_msgs.msg import Header
from dream_msgs.msg import WaypointDataArray
import carla
import math
import numpy as np

class StanleyController(Node):
    def __init__(self):
        super().__init__('stanley_controller')
        self.sub_route = self.create_subscription(
            WaypointDataArray, '/global_route', self.on_route_received, 10)
        self.pub_control = self.create_publisher(WaypointDataArray, '/vehicle_control', 10)

        self.client = carla.Client("localhost", 2000)
        self.client.set_timeout(5.0)
        self.world = self.client.get_world()
        self.blueprint_library = self.world.get_blueprint_library()
        self.vehicle = None

        self.route = []  # 경로 저장
        self.k = 0.5  # Stanley gain
        self.max_steer = math.radians(30)  # 최대 조향각

        self.timer = self.create_timer(0.1, self.control_loop)  # 10Hz 실행
        self.get_logger().info("Stanley Controller Node Started")

        self.spawned = False

    def spawn_vehicle(self, spawn_loc):
        """ 받은 경로의 시작점에 차량 스폰 """
        spawn_transform = carla.Transform(
            carla.Location(x=spawn_loc[0], y=spawn_loc[1], z=0.5),
            carla.Rotation(yaw=0.0)
        )
        vehicle_bp = self.blueprint_library.filter('model3')[0]
        self.vehicle = self.world.try_spawn_actor(vehicle_bp, spawn_transform)
        if self.vehicle:
            self.get_logger().info(f"Vehicle spawned at location: {spawn_loc}")
            self.spawned = True
        else:
            self.get_logger().error("Failed to spawn vehicle.")

    def on_route_received(self, msg):
        """ 경로 수신 시, 보간하고 차량 스폰 """
        raw_route = [(wp.x, wp.y) for wp in msg.waypoints]
        if len(raw_route) < 2:
            self.get_logger().warn("Received route is too short.")
            return

        # 10cm 간격으로 보간
        self.route = self.interpolate_route(raw_route, interval=0.1)
        self.get_logger().info(f"Interpolated route with {len(self.route)} waypoints.")

        # 차량이 아직 스폰되지 않았다면 첫 번째 점에서 스폰
        if not self.spawned:
            self.spawn_vehicle(self.route[0])

    def interpolate_route(self, points, interval=0.1):
        """ 경로를 주어진 간격 (m)으로 보간 """
        interpolated = []
        for i in range(len(points) - 1):
            x0, y0 = points[i]
            x1, y1 = points[i + 1]
            dist = math.hypot(x1 - x0, y1 - y0)
            num_points = int(dist / interval)
            for j in range(num_points):
                t = j / num_points
                x = x0 + t * (x1 - x0)
                y = y0 + t * (y1 - y0)
                interpolated.append((x, y))
        interpolated.append(points[-1])  # 마지막 점 추가
        return interpolated

    def control_loop(self):
        """ Stanley Controller 제어 루프 """
        if not self.vehicle or len(self.route) < 2:
            return

        vehicle_transform = self.vehicle.get_transform()
        vehicle_location = vehicle_transform.location
        vehicle_yaw = math.radians(vehicle_transform.rotation.yaw)

        # 현재 위치에서 가장 가까운 경로점 탐색
        closest_index = self.find_closest_index(vehicle_location)
        target_index = min(closest_index + 5, len(self.route) - 1)  # 약간 앞을 보게

        wp_x, wp_y = self.route[target_index]

        heading_vector = np.array([math.cos(vehicle_yaw), math.sin(vehicle_yaw)])
        waypoint_vector = np.array([wp_x - vehicle_location.x, wp_y - vehicle_location.y])

        # 경로 각도 편차 계산
        path_yaw = math.atan2(waypoint_vector[1], waypoint_vector[0])
        heading_error = path_yaw - vehicle_yaw
        heading_error = math.atan2(math.sin(heading_error), math.cos(heading_error))

        # 크로스트랙 오차 계산
        cross_track_error = np.linalg.norm(waypoint_vector)
        cte_sign = np.sign(np.cross(heading_vector, waypoint_vector))
        cross_track_error *= cte_sign

        # 조향각 계산
        steer_angle = heading_error + math.atan2(self.k * cross_track_error, 1.0)
        steer_angle = max(-self.max_steer, min(self.max_steer, steer_angle))

        # 도착 검사 (마지막 경로점에서 1m 이내)
        last_wp_x, last_wp_y = self.route[-1]
        distance_to_goal = math.hypot(vehicle_location.x - last_wp_x, vehicle_location.y - last_wp_y)
        if distance_to_goal <= 1.0:
            self.get_logger().info("목표 지점 도착! 차량 정지")
            control = carla.VehicleControl()
            control.throttle = 0.0
            control.brake = 1.0
            self.vehicle.apply_control(control)
            return

        # 차량 제어 명령 적용
        control = carla.VehicleControl()
        control.throttle = 0.3
        control.steer = steer_angle / self.max_steer
        self.vehicle.apply_control(control)

    def find_closest_index(self, location):
        """ 현재 차량 위치에서 가장 가까운 경로점 인덱스 반환 """
        min_dist = float('inf')
        closest_idx = 0
        for i, (x, y) in enumerate(self.route):
            dist = math.hypot(location.x - x, location.y - y)
            if dist < min_dist:
                min_dist = dist
                closest_idx = i
        return closest_idx


def main(args=None):
    rclpy.init(args=args)
    node = StanleyController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

