#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import Header
import carla
from dream_msgs.msg import WaypointData, WaypointDataArray

class WaypointPublisher(Node):
    def __init__(self):
        super().__init__('waypoint_publisher')
        # global_waypoints 토픽으로 WaypointDataArray 퍼블리셔
        self.publisher_ = self.create_publisher(WaypointDataArray, '/global_waypoints', 10)

        # CARLA 연결 및 웨이포인트 캐싱 (일관된 해상도 사용)
        self.wp_resolution = 1.0  # meters
        client = carla.Client("localhost", 2000)
        client.set_timeout(5.0)
        self.world = client.get_world()
        self.carla_map = self.world.get_map()
        self.all_waypoints = self.carla_map.generate_waypoints(self.wp_resolution)

        # 5초마다 웨이포인트 퍼블리시
        self.timer_ = self.create_timer(5.0, self.publish_waypoints)
        self.get_logger().info('WaypointPublisher started.')

    def publish_waypoints(self):
        # 캐시된 웨이포인트 사용
        msg_array = WaypointDataArray()
        msg_array.header = Header()
        msg_array.header.stamp = self.get_clock().now().to_msg()
        msg_array.header.frame_id = 'map'

        for wp in self.all_waypoints:
            w_msg = WaypointData()
            w_msg.id = wp.id
            loc = wp.transform.location
            w_msg.x, w_msg.y, w_msg.z = float(loc.x), float(loc.y), float(loc.z)
            rot = wp.transform.rotation
            w_msg.yaw = float(rot.yaw)
            w_msg.lane_type = str(wp.lane_type.name) if hasattr(wp.lane_type, 'name') else 'Unknown'

            # 이웃 정보
            left_wp = wp.get_left_lane()
            right_wp = wp.get_right_lane()
            w_msg.left_waypoint_id = left_wp.id if left_wp else 0
            w_msg.right_waypoint_id = right_wp.id if right_wp else 0
            # 전방 이웃을 같은 해상도로 지정
            next_wps = wp.next(self.wp_resolution)
            w_msg.next_waypoint_ids = [nwp.id for nwp in next_wps]

            msg_array.waypoints.append(w_msg)

        self.publisher_.publish(msg_array)
        self.get_logger().info(f'Published {len(msg_array.waypoints)} waypoints.')


def main(args=None):
    rclpy.init(args=args)
    node = WaypointPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
