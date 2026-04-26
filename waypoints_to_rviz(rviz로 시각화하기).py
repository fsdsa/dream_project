#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import Header
from dream_msgs.msg import WaypointDataArray

class WaypointVisualizer(Node):
    def __init__(self):
        super().__init__('waypoint_visualizer')
        # Publisher for RViz markers
        self.marker_pub = self.create_publisher(MarkerArray, 'visualization_marker_array', 10)
        # Subscribe to global waypoints topic
        self.create_subscription(WaypointDataArray, '/global_waypoints', self.waypoint_callback, 10)
        self.get_logger().info('WaypointVisualizer node started.')

    def waypoint_callback(self, msg: WaypointDataArray):
        marker_array = MarkerArray()
        # Use the same header as the incoming waypoints
        header = Header()
        header.stamp = msg.header.stamp
        header.frame_id = msg.header.frame_id

        # Use a simple index for marker IDs to stay within 32-bit int range
        for idx, wp in enumerate(msg.waypoints):
            marker = Marker()
            marker.header = header
            marker.ns = 'waypoints'
            marker.id = idx  # unique 32-bit integer ID
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            # Set position
            marker.pose.position.x = wp.x
            marker.pose.position.y = -wp.y
            marker.pose.position.z = wp.z
            # No orientation for sphere
            marker.pose.orientation.w = 1.0
            # Small fixed scale for visibility
            marker.scale.x = 0.2
            marker.scale.y = 0.2
            marker.scale.z = 0.2
            # Color: white with full opacity
            marker.color.r = 1.0
            marker.color.g = 1.0
            marker.color.b = 1.0
            marker.color.a = 1.0
            # Persistent markers by default (lifetime = 0)
            marker_array.markers.append(marker)

        # Publish all markers at once
        self.marker_pub.publish(marker_array)
        self.get_logger().info(f'Published {len(marker_array.markers)} waypoint markers.')


def main(args=None):
    rclpy.init(args=args)
    node = WaypointVisualizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

