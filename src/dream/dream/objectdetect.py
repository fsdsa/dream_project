#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
import sensor_msgs_py.point_cloud2 as pc2
import numpy as np
from sklearn.cluster import DBSCAN
from geometry_msgs.msg import PoseArray, Pose

class LidarDBSCANNode(Node):
    """
    LiDAR 데이터를 구독하여 높이 기반 ROI 필터링 후 2D DBSCAN 클러스터링을 수행하고,
    각 클러스터의 중심 좌표를 PoseArray로 퍼블리시합니다.
    """
    def __init__(self):
        super().__init__('lidar_dbscan_node')
        # 파라미터 선언
        self.declare_parameter('lidar_topic', '/carla/ego_vehicle/lidar')
        self.declare_parameter('z_min', -3.3)
        self.declare_parameter('z_max', -2.5)
        self.declare_parameter('dbscan_eps', 1.5)
        self.declare_parameter('dbscan_min_samples', 20)
        self.declare_parameter('dbscan_max_samples', 300)

        # 파라미터 값 가져오기
        self.lidar_topic = self.get_parameter('lidar_topic').value
        self.z_min = self.get_parameter('z_min').value
        self.z_max = self.get_parameter('z_max').value
        self.eps = self.get_parameter('dbscan_eps').value
        self.min_samples = self.get_parameter('dbscan_min_samples').value
        self.max_samples = self.get_parameter('dbscan_max_samples').value

        # 퍼블리셔 & 서브스크라이버
        self.roi_pub = self.create_publisher(PointCloud2, 'roi_points', 1)
        self.center_pub = self.create_publisher(PoseArray, 'dbscan_centers', 1)
        self.create_subscription(
            PointCloud2,
            self.lidar_topic,
            self.callback,
            1
        )
        self.get_logger().info(f'[LidarDBSCANNode] Subscribed to: {self.lidar_topic}')

    def callback(self, msg: PointCloud2):
        # PointCloud2 -> list of (x,y,z)
        pts_list = [
            (float(x), float(y), float(z))
            for x, y, z in pc2.read_points(
                msg, field_names=('x','y','z'), skip_nans=True)
        ]
        if not pts_list:
            return

        # 높이(z) ROI 필터링
        roi = [p for p in pts_list if self.z_min < p[2] < self.z_max]
        if len(roi) < self.min_samples:
            return

        # ROI 퍼블리시
        header = msg.header
        roi_msg = pc2.create_cloud_xyz32(header, roi)
        self.roi_pub.publish(roi_msg)

        # 2D DBSCAN (XY 평면)
        pts = np.array(roi)
        xy = pts[:, :2]
        clustering = DBSCAN(eps=self.eps, min_samples=self.min_samples).fit(xy)
        labels = clustering.labels_

        # 클러스터 중심 PoseArray 생성
        center_arr = PoseArray()
        center_arr.header = header

        for lbl in set(labels):
            if lbl == -1:
                continue  # 노이즈
            cluster_pts = pts[labels == lbl]
            count = cluster_pts.shape[0]
            if count < self.min_samples or count > self.max_samples:
                continue

            # bounding box 중심 계산
            min_pt = cluster_pts.min(axis=0)
            max_pt = cluster_pts.max(axis=0)
            center = (min_pt + max_pt) / 2.0

            pose = Pose()
            pose.position.x = float(center[0])
            pose.position.y = -float(center[1])
            pose.position.z = float(center[2])
            pose.orientation.w = 1.0
            center_arr.poses.append(pose)

        # 퍼블리시
        self.center_pub.publish(center_arr)


def main(args=None):
    rclpy.init(args=args)
    node = LidarDBSCANNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

