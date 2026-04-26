#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import Header
from dream_msgs.msg import WaypointDataArray
import numpy as np
from scipy.interpolate import splprep, splev

class BsplineSphereMultiPublisher(Node):
    def __init__(self):
        super().__init__('bspline_sphere_multi_publisher')
        # /global_route 토픽 구독 (WaypointDataArray)
        self.subscription = self.create_subscription(
            WaypointDataArray,
            '/global_route',
            self.route_callback,
            10
        )
        # smoothing parameter 값에 따른 MarkerArray 퍼블리셔들을 생성
        self.s_values = [0.0, 0.3, 0.6, 0.9]
        self.marker_pubs = {}
        for s in self.s_values:
            # 토픽 이름에 소수점을 밑줄로 변환하여 사용
            topic_name = f"/route_marker_s_{str(s).replace('.', '_')}"
            self.marker_pubs[s] = self.create_publisher(MarkerArray, topic_name, 10)
            self.get_logger().info(f"Created publisher for topic {topic_name}")
        self.sphere_scale = 1.5
        self.spacing = 4.0

    def route_callback(self, msg: WaypointDataArray):
        if len(msg.waypoints) < 4:
            self.get_logger().warn("Not enough waypoints for B-spline interpolation.")
            return

        # 원본 웨이포인트 좌표 추출
        x = [wp.x for wp in msg.waypoints]
        y = [-wp.y for wp in msg.waypoints]
        z = [wp.z for wp in msg.waypoints]
        data = [x, y, z]
        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = "map"

        total_markers = 0
        for s in self.s_values:
            try:
                tck, u = splprep(data, s=s, k=3)
            except Exception as e:
                self.get_logger().error(f"B-spline interpolation failed for s={s}: {e}")
                continue

            # Dense 샘플링 (예: 1000점)
            dense_n = 1000
            u_dense = np.linspace(0, 1, dense_n)
            out_dense = splev(u_dense, tck)
            points_dense = np.array(out_dense).T  # shape: (dense_n, 3)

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

            # 각 s 값에 따른 색상 결정
            if np.isclose(s, 0.0):
                color = (1.0, 0.5, 0.0)   # 주황색
            elif np.isclose(s, 0.3):
                color = (0.0, 0.0, 1.0)   # 파란색
            elif np.isclose(s, 0.6):
                color = (0.0, 1.0, 0.0)   # 초록색
            elif np.isclose(s, 0.9):
                color = (1.0, 0.0, 0.0)   # 빨간색
            else:
                color = (1.0, 1.0, 1.0)   # 흰색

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
                marker.lifetime.sec = 0
                marker_array.markers.append(marker)
            self.marker_pubs[s].publish(marker_array)
            self.get_logger().info(f"Published {len(marker_array.markers)} markers on topic /route_marker_s_{str(s).replace('.', '_')}.")
            total_markers += len(marker_array.markers)
        
def main(args=None):
    rclpy.init(args=args)
    node = BsplineSphereMultiPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

