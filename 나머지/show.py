#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import pandas as pd
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point

class WaypointMarkerPublisher(Node):
    def __init__(self):
        super().__init__('waypoint_marker_publisher')
        # 퍼블리시할 토픽 선언
        self.pub = self.create_publisher(Marker, 'waypoint_markers', 10)

        # 설정값
        self.frame_id = 'map'  # RViz Fixed Frame과 일치시킬 것
        csv_file = self.declare_parameter('csv_file', 'waypoints_filtered.csv').value
        point_size = self.declare_parameter('point_size', 0.2).value  # m 단위

        # CSV 로드
        df = pd.read_csv(csv_file)
        self.get_logger().info(f"Loaded {len(df)} points from '{csv_file}'")

        # Marker 메시지 구성
        marker = Marker()
        marker.header.frame_id = self.frame_id
        marker.ns = 'waypoints'
        marker.id = 0
        marker.type = Marker.POINTS
        marker.action = Marker.ADD

        # 포인트 크기 (x, y 는 너비/높이, z 축은 무시됨)
        marker.scale.x = float(point_size)
        marker.scale.y = float(point_size)
        marker.scale.z = 5.0

        # 마커 색상 (빨간색, 불투명)
        marker.color.r = 1.0
        marker.color.g = 0.0
        marker.color.b = 0.0
        marker.color.a = 1.0

        # CSV의 각 좌표를 Point 메시지로 추가
        for _, row in df.iterrows():
            p = Point()
            p.x = float(row['x'])
            p.y = float(row['y'])
            p.z = float(row['z'])
            marker.points.append(p)

        self.marker = marker

        # 1Hz로 반복 퍼블리시
        self.timer = self.create_timer(1.0, self.publish_markers)

    def publish_markers(self):
        now = self.get_clock().now().to_msg()
        self.marker.header.stamp = now
        self.pub.publish(self.marker)

def main(args=None):
    rclpy.init(args=args)
    node = WaypointMarkerPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

