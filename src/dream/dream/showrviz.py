#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from dream_msgs.msg import WaypointDataArray
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point

class WaypointSpeedVisualizer(Node):
    def __init__(self):
        super().__init__('waypoint_speed_visualizer')
        # 구독: 전역 경로(웨이포인트 + 속도)
        self.sub_route = self.create_subscription(
            WaypointDataArray,
            '/global_route',
            self.route_callback,
            10
        )
        # 퍼블리시: MarkerArray for RViz
        self.pub_markers = self.create_publisher(
            MarkerArray,
            '/waypoint_speed_markers',
            10
        )
        self.frame_id = 'map'
        self.get_logger().info('Waypoint Speed Visualizer started.')

    def route_callback(self, msg: WaypointDataArray):
        markers = MarkerArray()
        for idx, wp in enumerate(msg.waypoints):
            marker = Marker()
            marker.header.frame_id = self.frame_id
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = 'waypoint_speeds'
            marker.id = idx
            marker.type = Marker.CUBE
            marker.action = Marker.ADD
            # 위치: 바닥 위에 세우기 위해 z = speed/2
            marker.pose.position.x = wp.x
            marker.pose.position.y = -wp.y
            marker.pose.position.z = wp.speed / 2.0
            marker.pose.orientation.x = 0.0
            marker.pose.orientation.y = 0.0
            marker.pose.orientation.z = 0.0
            marker.pose.orientation.w = 1.0
            # 크기: x, y 고정, z = 속도
            marker.scale.x = 0.2
            marker.scale.y = 0.2
            marker.scale.z = wp.speed
            # 색상: 속도 비례 색상 예시 (파란->빨강)
            # normalize speed to [0, max_speed]
            max_speed = max([w.speed for w in msg.waypoints]) if msg.waypoints else 1.0
            ratio = wp.speed / max_speed
            marker.color.r = ratio
            marker.color.g = 1.0 - ratio
            marker.color.b = 0.0
            marker.color.a = 0.8
            # 지속 시간
            marker.lifetime.sec = 0
            marker.lifetime.nanosec = 0
            markers.markers.append(marker)
        # 퍼블리시
        self.pub_markers.publish(markers)


def main(args=None):
    rclpy.init(args=args)
    node = WaypointSpeedVisualizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

