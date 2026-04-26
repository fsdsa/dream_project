#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import math
import random

from nav_msgs.msg import Odometry
from carla_msgs.msg import CarlaEgoVehicleControl
from dream_msgs.msg import WaypointDataArray
import carla

# RRT 노드에서 사용할 트리의 노드를 나타내는 클래스
class NodeState:
    def __init__(self, x, y, parent=None):
        self.x = x
        self.y = y
        self.parent = parent

def quaternion_to_yaw(orientation):
    """
    ROS Quaternion 메시지 -> Yaw (라디안)
    """
    qx = orientation.x
    qy = orientation.y
    qz = orientation.z
    qw = orientation.w
    # 표준 변환 공식
    yaw = math.atan2(2.0 * (qw * qz + qx * qy),
                     1.0 - 2.0 * (qy * qy + qz * qz))
    return yaw

def euc_distance(x1, y1, x2, y2):
    """
    2D 평면상 두 점 사이의 유클리드 거리 계산
    """
    return math.sqrt((x2 - x1)**2 + (y2 - y1)**2)

class RRTLocalPlanner(Node):
    def __init__(self):
        super().__init__('rrt_local_planner')

        # 전역 경로 토픽 구독
        self.route_sub = self.create_subscription(
            WaypointDataArray,
            '/global_route',
            self.global_route_callback,
            10
        )

        # 오도메트리 토픽 구독
        self.odom_sub = self.create_subscription(
            Odometry,
            '/carla/ego_vehicle/odometry',
            self.odom_callback,
            10
        )

        # 차량 제어 명령 퍼블리셔
        self.control_pub = self.create_publisher(
            CarlaEgoVehicleControl,
            '/carla/ego_vehicle/vehicle_control_cmd',
            10
        )

        # 전역 경로와 차량 상태 저장
        self.global_path = []  # 각 원소: (x, y, yaw)
        self.current_pose = None

        # RRT 알고리즘 매개변수
        self.rrt_max_iters = 500         # 최대 반복 횟수
        self.step_size = 1.0             # 노드 확장 step (m)
        self.goal_threshold = 2.0        # goal 도달 임계값 (m)

        # 제어 관련 매개변수
        self.cruise_throttle = 0.4

        # CARLA 디버그 드로잉: 경로 시각화 등
        self.client = carla.Client("localhost", 2000)
        self.client.set_timeout(2.0)
        self.world = self.client.get_world()
        self.debug = self.world.debug

        # 타이머: 주기적으로 RRT 플래너 실행 (예: 0.1초마다)
        self.timer = self.create_timer(0.1, self.rrt_planner_loop)

        self.get_logger().info("RRT local planner node started.")

    def global_route_callback(self, msg: WaypointDataArray):
        """
        전역 경로(waypoints) 수신
        """
        self.global_path.clear()
        for wp in msg.waypoints:
            # 전역 경로의 좌표는 그대로 저장 (이미 원하는 좌표계로 퍼블리시되었다고 가정)
            self.global_path.append((wp.x, wp.y, wp.yaw))
        self.get_logger().info(f"Global route received with {len(self.global_path)} waypoints.")

    def odom_callback(self, msg: Odometry):
        """
        오도메트리 데이터를 통해 현재 차량 pose 업데이트
        """
        self.current_pose = msg.pose.pose

    def is_collision_free(self, x1, y1, x2, y2):
        """
        x1,y1과 x2,y2 사이의 경로가 장애물과 충돌하지 않는지 판단하는 함수
        현재는 placeholder로 항상 True를 반환한다.
        실제 적용 시 센서나 지도 정보를 바탕으로 구현해야 함.
        """
        return True

    def rrt_planner_loop(self):
        """
        RRT 플래너를 실행하여 현재 위치에서 전역 경로의 마지막 waypoint까지의 경로를 생성하고,
        경로를 따라 차량 제어 명령을 생성하는 간단한 예제.
        """
        if self.current_pose is None or not self.global_path:
            self.get_logger().info("Waiting for current pose and global route...")
            return

        # 차량의 현재 위치 (odometry의 좌표계는 그대로 사용)
        start_x = self.current_pose.position.x
        start_y = self.current_pose.position.y

        # 목표: 전역 경로의 마지막 waypoint
        goal_x, goal_y, _ = self.global_path[-1]

        # 샘플링 영역을 시작점과 목표를 포함하는 영역으로 동적 설정
        sample_range_x = (min(start_x, goal_x) - 5, max(start_x, goal_x) + 5)
        sample_range_y = (min(start_y, goal_y) - 5, max(start_y, goal_y) + 5)

        path = self.rrt_planner(start_x, start_y, goal_x, goal_y, sample_range_x, sample_range_y)
        if not path:
            self.get_logger().warn("RRT failed to find a path.")
            return

        self.get_logger().info(f"RRT found a path with {len(path)} nodes.")

        # 경로 시각화: RRT 경로를 CARLA의 디버그 드로잉으로 표시 (노란색 선)
        self.visualize_path(path)

        # 간단한 제어 예시: 경로의 lookahead 노드(예: 3번째 노드)를 목표로 삼아 steering 계산
        target_index = min(3, len(path)-1)
        target_node = path[target_index]
        steering_angle = math.atan2(target_node.y - start_y, target_node.x - start_x)
        # 간단한 정규화: steering 범위를 [-1, 1]로 가정 (실제로는 차량 동역학을 고려해야 함)
        normalized_steer = steering_angle / (math.pi / 2)
        control_msg = CarlaEgoVehicleControl()
        control_msg.throttle = self.cruise_throttle
        control_msg.steer = normalized_steer
        control_msg.brake = 0.0
        control_msg.hand_brake = False
        control_msg.reverse = False
        self.control_pub.publish(control_msg)

    def rrt_planner(self, start_x, start_y, goal_x, goal_y, sample_range_x, sample_range_y):
        """
        RRT 알고리즘을 이용해 start에서 goal까지 경로를 생성한다.
        - 장애물 충돌 체크는 is_collision_free()로 수행 (현재는 항상 True)
        - 반환: start부터 goal까지의 노드 리스트 (각 노드는 NodeState 객체)
        """
        start_node = NodeState(start_x, start_y)
        tree = [start_node]
        for i in range(self.rrt_max_iters):
            # 10% 확률로 목표점 직접 샘플링 (bias)
            if random.random() < 0.1:
                sample_x, sample_y = goal_x, goal_y
            else:
                sample_x = random.uniform(sample_range_x[0], sample_range_x[1])
                sample_y = random.uniform(sample_range_y[0], sample_range_y[1])
            # 최근접 노드 찾기
            nearest = min(tree, key=lambda node: euc_distance(node.x, node.y, sample_x, sample_y))
            theta = math.atan2(sample_y - nearest.y, sample_x - nearest.x)
            new_x = nearest.x + self.step_size * math.cos(theta)
            new_y = nearest.y + self.step_size * math.sin(theta)
            # 충돌 체크
            if not self.is_collision_free(nearest.x, nearest.y, new_x, new_y):
                continue
            new_node = NodeState(new_x, new_y, nearest)
            tree.append(new_node)
            # 목표에 도달했다면 종료
            if euc_distance(new_x, new_y, goal_x, goal_y) < self.goal_threshold:
                goal_node = NodeState(goal_x, goal_y, new_node)
                tree.append(goal_node)
                return self.reconstruct_path(goal_node)
        return None

    def reconstruct_path(self, goal_node):
        """
        목표 노드에서 시작 노드까지 부모 링크를 따라 역추적하여 경로를 재구성한다.
        """
        path = []
        current = goal_node
        while current is not None:
            path.append(current)
            current = current.parent
        path.reverse()
        return path

    def visualize_path(self, path):
        """
        RRT로 생성된 경로를 CARLA 디버그 드로잉(노란 선)으로 시각화한다.
        """
        for i in range(len(path) - 1):
            n1 = path[i]
            n2 = path[i+1]
            loc1 = carla.Location(x=float(n1.x), y=float(n1.y), z=0.2)
            loc2 = carla.Location(x=float(n2.x), y=float(n2.y), z=0.2)
            self.debug.draw_line(loc1, loc2, thickness=0.05, 
                                  color=carla.Color(255, 255, 0), life_time=0.2,
                                  persistent_lines=False)

    def get_lookahead_point(self, curr_x, curr_y):
        """
        현재 (curr_x, curr_y) 위치에서 전역 경로를 탐색하여, 
        lookahead_distance 이상 떨어진 첫 번째 웨이포인트를 반환한다.
        """
        closest_dist = float('inf')
        closest_idx = 0
        for i, (wx, wy, _) in enumerate(self.global_path):
            dist = euc_distance(curr_x, curr_y, wx, wy)
            if dist < closest_dist:
                closest_dist = dist
                closest_idx = i

        for j in range(closest_idx, len(self.global_path)):
            wx, wy, _ = self.global_path[j]
            dist = euc_distance(curr_x, curr_y, wx, wy)
            if dist >= self.lookahead_distance:
                return wx, wy
        if self.global_path:
            return self.global_path[-1][0], self.global_path[-1][1]
        return None

def main(args=None):
    rclpy.init(args=args)
    node = RRTLocalPlanner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Keyboard Interrupt (Ctrl+C) received.")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

