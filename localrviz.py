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
        self.route_sub = self.create_subscription(
            WaypointDataArray, '/global_route', self.route_callback, 10)
        self.odom_sub  = self.create_subscription(
            Odometry, '/carla/ego_vehicle/odometry', self.odom_callback, 10)

        # B-spline
        self.s_values   = [0.5]
        self.marker_pubs = {}
        for s in self.s_values:
            topic = f"/route_marker_s_{str(s).replace('.', '_')}"
            self.marker_pubs[s] = self.create_publisher(MarkerArray, topic, 10)
        self.sphere_scale = 1.5
        self.spacing      = 4.0

        # Vehicle cube
        self.cube_length = 5.0
        self.cube_width  = 2.0
        self.cube_height = 2.0
        self.vehicle_pub = self.create_publisher(Marker, '/vehicle_marker', 10)

        # Speed bars
        self.speed_pub = self.create_publisher(MarkerArray, '/route_speed_bars', 10)
        self.bar_width = 0.5
        self.vmax      = 20.0

    def route_callback(self, msg: WaypointDataArray):
        if len(msg.waypoints) < 4:
            self.get_logger().warn("Not enough waypoints.")
            return

        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = "map"

        # B-spline spheres
        x = [wp.x for wp in msg.waypoints]
        y = [-wp.y for wp in msg.waypoints]
        z = [wp.z for wp in msg.waypoints]
        data = [x, y, z]

        for s in self.s_values:
            try:
                tck, u = splprep(data, s=s, k=3)
            except Exception as e:
                self.get_logger().error(f"s={s} spline failed: {e}")
                continue
            dense_n   = 1000
            u_dense   = np.linspace(0,1,dense_n)
            out_dense = splev(u_dense, tck)
            pts_dense = np.array(out_dense).T
            dists     = np.linalg.norm(np.diff(pts_dense,axis=0),axis=1)
            arc_len   = np.concatenate(([0],np.cumsum(dists)))
            total_len = arc_len[-1]
            target_ds = np.arange(0, total_len, self.spacing)

            new_pts = []
            for td in target_ds:
                u_t = np.interp(td, arc_len, u_dense)
                pt  = splev(u_t, tck)
                new_pts.append((pt[0], pt[1], pt[2]))

            marray = MarkerArray()
            for i, (px, py, pz) in enumerate(new_pts):
                m = Marker()
                m.header = header
                m.ns     = f"smoothed_route_s_{s}"
                m.id     = i
                m.type   = Marker.SPHERE
                m.action = Marker.ADD
                m.pose.position.x = float(px)
                m.pose.position.y = float(py)
                m.pose.position.z = float(pz)
                m.pose.orientation.w = 1.0
                m.scale.x = float(self.sphere_scale)
                m.scale.y = float(self.sphere_scale)
                m.scale.z = float(self.sphere_scale)
                m.color.r = 0.0
                m.color.g = 0.0
                m.color.b = 1.0
                m.color.a = 1.0
                marray.markers.append(m)
            self.marker_pubs[s].publish(marray)

        # Speed bars
        bar_array = MarkerArray()
        for i, wp in enumerate(msg.waypoints):
            m = Marker()
            m.header = header
            m.ns     = "route_speed_bar"
            m.id     = i
            m.type   = Marker.CUBE
            m.action = Marker.ADD
            m.pose.position.x = float(wp.x)
            m.pose.position.y = float(-wp.y)
            m.pose.position.z = float(wp.speed) / 2.0
            m.pose.orientation.w = 1.0
            m.scale.x = float(self.bar_width)
            m.scale.y = float(self.bar_width)
            m.scale.z = float(wp.speed)
            t = min(wp.speed / self.vmax, 1.0)
            m.color.r = 1.0 - t
            m.color.g = 0.0
            m.color.b = t
            m.color.a = 1.0
            bar_array.markers.append(m)
        self.speed_pub.publish(bar_array)

    def odom_callback(self, msg: Odometry):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))

        m = Marker()
        m.header = Header()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = "map"
        m.ns   = "vehicle_cube"
        m.id   = 0
        m.type = Marker.CUBE
        m.action = Marker.ADD
        m.pose.position.x = float(x)
        m.pose.position.y = float(y)
        m.pose.position.z = float(self.cube_height/2.0)
        m.pose.orientation.x = 0.0
        m.pose.orientation.y = 0.0
        m.pose.orientation.z = math.sin(yaw/2.0)
        m.pose.orientation.w = math.cos(yaw/2.0)
        m.scale.x = float(self.cube_length)
        m.scale.y = float(self.cube_width)
        m.scale.z = float(self.cube_height)
        m.color.r = 1.0
        m.color.g = 0.0
        m.color.b = 0.0
        m.color.a = 1.0
        self.vehicle_pub.publish(m)

def main(args=None):
    rclpy.init(args=args)
    node = CombinedPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

