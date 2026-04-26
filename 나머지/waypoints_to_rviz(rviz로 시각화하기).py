#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import Header
from dream_msgs.msg import WaypointDataArray

# 타겟 waypoint id (uint64)
TARGET_WAYPOINT_ID = 7403925809211710768



class WaypointVisualizer(Node):
    def __init__(self):
        super().__init__('waypoint_visualizer')
        # /carla/waypoints 토픽 구독 (타입: WaypointDataArray)
        self.subscription = self.create_subscription(
            WaypointDataArray,
            '/global_waypoints',
            self.waypoints_callback,
            10
        )
        # MarkerArray 퍼블리셔 생성 (예: /waypoint_markers)
        self.marker_pub = self.create_publisher(MarkerArray, '/waypoint_markers', 10)
        self.get_logger().info("Waypoint visualizer 노드 시작됨.")

    def waypoints_callback(self, msg: WaypointDataArray):
        marker_array = MarkerArray()
        # 각 waypoint에 대해 Marker 생성
        for i, wp in enumerate(msg.waypoints):
            # 기본 구체 마커 생성
            marker = Marker()
            marker.header = msg.header
            marker.ns = "waypoints"
            marker.id = i  # 각 마커에 대해 고유 id (인덱스 사용)
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            marker.pose.position.x = wp.x
            marker.pose.position.y = wp.y
            marker.pose.position.z = wp.z
            marker.pose.orientation.w = 1.0
            marker.scale.x = 0.5
            marker.scale.y = 0.5
            marker.scale.z = 0.5
            
            # 기본 색상은 빨간색
            marker.color.r = 1.0
            marker.color.g = 0.0
            marker.color.b = 0.0
            marker.color.a = 1.0
            
            # 타겟 waypoint이면 색상 변경 (예: 파란색)
            if wp.id == TARGET_WAYPOINT_ID:
                marker.color.r = 0.0
                marker.color.g = 0.0
                marker.color.b = 1.0

            marker.lifetime.sec = 0
            marker_array.markers.append(marker)
            
            # 타겟 waypoint에 대해서 텍스트 마커 추가 ("this")
            if wp.id == TARGET_WAYPOINT_ID:
                text_marker = Marker()
                text_marker.header = msg.header
                text_marker.ns = "waypoints_text"
                # 고유 id는 기본 마커 id와 겹치지 않도록 별도의 번호 사용
                text_marker.id = i + 10000  
                text_marker.type = Marker.TEXT_VIEW_FACING
                text_marker.action = Marker.ADD
                # 기본 마커 위치 위쪽 약 0.7m 오프셋
                text_marker.pose.position.x = wp.x
                text_marker.pose.position.y = wp.y
                text_marker.pose.position.z = wp.z + 1.5
                text_marker.pose.orientation.w = 1.0
                text_marker.scale.z = 2.0  # 텍스트 크기
                text_marker.color.r = 1.0
                text_marker.color.g = 1.0
                text_marker.color.b = 1.0
                text_marker.color.a = 1.0
                text_marker.text = "this"
                text_marker.lifetime.sec = 0
                marker_array.markers.append(text_marker)

        self.marker_pub.publish(marker_array)
        self.get_logger().info(f"{len(marker_array.markers)}개의 마커 퍼블리시됨.")

def main(args=None):
    rclpy.init(args=args)
    node = WaypointVisualizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Waypoint visualizer 노드 종료 중...")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

