#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import Header
from nav_msgs.msg import Odometry
from dream_msgs.msg import WaypointDataArray
import numpy as np
from scipy.interpolate import splprep, splev
import math

class CombinedPublisher(Node):
    def __init__(self):
        super().__init__('combined_publisher')
        # /global_route 토픽 구독 (B-spline 경로 마커)
        self.route_sub = self.create_subscription(
            WaypointDataArray,
            '/global_route',
            self.route_callback,
            10
        )
        # 차량 오도메트리 토픽 구독 (차량 위치 및 자세)
        self.odom_sub = self.create_subscription(
            Odometry,
            '/carla/ego_vehicle/odometry',
            self.odom_callback,
            10
        )
        
        # B-spline 보간을 위한 smoothing parameter (0.5만 사용)
        self.s_values = [0.5]
        self.marker_pubs = {}
        for s in self.s_values:
            topic_name = f"/route_marker_s_{str(s).replace('.', '_')}"
            self.marker_pubs[s] = self.create_publisher(MarkerArray, topic_name, 10)
            self.get_logger().info(f"Created publisher for route markers topic {topic_name}")
            
        self.sphere_scale = 1.5     # 각 경로 점을 표시할 sphere의 크기
        self.spacing = 4.0          # 경로 재샘플링 간격 (미터 단위)
        
        # 차량 큐브 마커 크기 설정 (길이, 너비, 높이)
        self.cube_length = 5.0  # 길이 5m
        self.cube_width = 2.0   # 너비 2m
        self.cube_height = 2.0  # 높이 2m
        # 차량의 위치를 표시할 cube marker 퍼블리셔
        self.vehicle_marker_pub = self.create_publisher(Marker, '/vehicle_marker', 10)

    def route_callback(self, msg: WaypointDataArray):
        if len(msg.waypoints) < 4:
            self.get_logger().warn("Not enough waypoints for B-spline interpolation.")
            return

        x = [wp.x for wp in msg.waypoints]
        y = [-wp.y for wp in msg.waypoints]
        z = [wp.z for wp in msg.waypoints]
        data = [x, y, z]
        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = "map"

        for s in self.s_values:
            try:
                tck, u = splprep(data, s=s, k=3)
            except Exception as e:
                self.get_logger().error(f"B-spline interpolation failed for s={s}: {e}")
                continue

            dense_n = 1000
            u_dense = np.linspace(0, 1, dense_n)
            out_dense = splev(u_dense, tck)
            points_dense = np.array(out_dense).T

            distances = np.linalg.norm(np.diff(points_dense, axis=0), axis=1)
            arc_lengths = np.concatenate(([0], np.cumsum(distances)))
            total_length = arc_lengths[-1]
            self.get_logger().info(f"s={s}: Total arc length: {total_length:.2f} m")

            target_distances = np.arange(0, total_length, self.spacing)
            new_points = []
            for td in target_distances:
                u_target = np.interp(td, arc_lengths, u_dense)
                pt = splev(u_target, tck)
                new_points.append([pt[0], pt[1], pt[2]])
            new_points = np.array(new_points)
            self.get_logger().info(f"s={s}: Resampled to {len(new_points)} points with spacing ~{self.spacing} m.")

            color = (0.0, 0.0, 1.0)
            marker_array = MarkerArray()
            for i, pt in enumerate(new_points):
                marker = Marker()
                marker.header = header
                marker.ns = f"smoothed_route_s_{s}"
                marker.id = i
                marker.type = Marker.SPHERE
                marker.action = Marker.ADD
                marker.pose.position.x = pt[0]
                marker.pose.position.y = pt[1]
                marker.pose.position.z = pt[2]
                marker.pose.orientation.w = 1.0
                marker.scale.x = self.sphere_scale
                marker.scale.y = self.sphere_scale
                marker.scale.z = self.sphere_scale
                marker.color.r = color[0]
                marker.color.g = color[1]
                marker.color.b = color[2]
                marker.color.a = 1.0
                marker_array.markers.append(marker)
            self.marker_pubs[s].publish(marker_array)

    def odom_callback(self, msg: Odometry):
        # 차량 위치 및 자세 추출
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))

        marker = Marker()
        marker.header = Header()
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.header.frame_id = "map"
        marker.ns = "vehicle_cube"
        marker.id = 0
        marker.type = Marker.CUBE
        marker.action = Marker.ADD

        # 위치 설정 (z는 절반 높이로)
        marker.pose.position.x = x
        marker.pose.position.y = y
        marker.pose.position.z = self.cube_height / 2.0

        # 회전 설정
        marker.pose.orientation.x = 0.0
        marker.pose.orientation.y = 0.0
        marker.pose.orientation.z = math.sin(yaw / 2.0)
        marker.pose.orientation.w = math.cos(yaw / 2.0)

        # 큐브 스케일: 지정한 크기 그대로 사용
        marker.scale.x = self.cube_length
        marker.scale.y = self.cube_width
        marker.scale.z = self.cube_height

        # 분홍색(pink)으로 표시
        marker.color.r = 1.0
        marker.color.g = 0.0
        marker.color.b = 0.0
        marker.color.a = 1.0

        self.vehicle_marker_pub.publish(marker)
        yaw_deg = math.degrees(yaw)
        self.get_logger().info(f"Vehicle position - x: {x:.2f}, y: {y:.2f}, yaw: {yaw_deg:.2f}°")


def main(args=None):
    rclpy.init(args=args)
    node = CombinedPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

