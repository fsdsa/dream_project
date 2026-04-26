# lidar_dbscan_node.py
#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
import sensor_msgs_py.point_cloud2 as pc2
import numpy as np
from sklearn.cluster import DBSCAN
from visualization_msgs.msg import Marker, MarkerArray
from builtin_interfaces.msg import Duration

class LidarDBSCANNode(Node):
    """
    LiDAR 데이터를 구독하여 높이 기반 ROI 필터링 후 3D DBSCAN 클러스터링을 수행하고,
    - 전처리(ROI) 결과를 /roi_points 토픽으로 퍼블리시
    - 각 클러스터의 축정렬 바운딩박스를 /dbscan_boxes 토픽으로 퍼블리시
    """
    def __init__(self):
        super().__init__('lidar_dbscan_node')
        # 파라미터 선언
        self.declare_parameter('lidar_topic', '/carla/ego_vehicle/lidar')
        self.declare_parameter('z_min', -3.3)
        self.declare_parameter('z_max', 3.0)
        self.declare_parameter('dbscan_eps', 1.5)
        self.declare_parameter('dbscan_min_samples', 20)

        # 파라미터 가져오기
        self.lidar_topic = self.get_parameter('lidar_topic').value
        self.z_min = self.get_parameter('z_min').value
        self.z_max = self.get_parameter('z_max').value
        self.eps = self.get_parameter('dbscan_eps').value
        self.min_samples = self.get_parameter('dbscan_min_samples').value

        # 퍼블리셔 & 서브스크라이버
        self.roi_pub = self.create_publisher(PointCloud2, 'roi_points', 1)
        self.marker_pub = self.create_publisher(MarkerArray, 'dbscan_boxes', 1)
        self.create_subscription(
            PointCloud2,
            self.lidar_topic,
            self.callback,
            1
        )
        self.get_logger().info(f'[LidarDBSCANNode] Subscribed to: {self.lidar_topic}')

    def callback(self, msg: PointCloud2):
        # 1) PointCloud2 → list of (x, y, z)
        pts_list = [
            (float(x), float(y), float(z))
            for x, y, z in pc2.read_points(msg,
                                           field_names=('x','y','z'),
                                           skip_nans=True)
        ]
        if not pts_list:
            return

        # 2) 높이 기준 ROI 필터 (360도 전 방향 포함)
        roi = [
            p for p in pts_list
            if self.z_min < p[2] < self.z_max
        ]
        if not roi:
            return

        # 3) 전처리(ROI) 결과 퍼블리시
        header = msg.header
        roi_msg = pc2.create_cloud_xyz32(header, roi)
        self.roi_pub.publish(roi_msg)

        # 클러스터링을 위한 최소 포인트 수 확인
        if len(roi) < self.min_samples:
            return

        # 4) numpy array 변환
        pts = np.array(roi)

        # 5) 3D DBSCAN 클러스터링
        clustering = DBSCAN(eps=self.eps, min_samples=self.min_samples).fit(pts)
        labels = clustering.labels_

        # 6) MarkerArray 생성 및 퍼블리시
        m_arr = MarkerArray()
        mid = 0
        for lbl in set(labels):
            if lbl == -1:
                continue  # 노이즈
            cluster = pts[labels == lbl]
            min_pt = cluster.min(axis=0)
            max_pt = cluster.max(axis=0)
            center = (min_pt + max_pt) / 2.0
            size = max_pt - min_pt

            m = Marker()
            m.header = msg.header
            m.ns = 'dbscan'
            m.id = mid
            m.type = Marker.CUBE
            m.action = Marker.ADD
            # 위치 & 크기
            m.pose.position.x, m.pose.position.y, m.pose.position.z = map(float, center)
            m.pose.orientation.w = 1.0
            m.scale.x, m.scale.y, m.scale.z = map(float, size)
            # 색상 & 투명도
            m.color.r, m.color.g, m.color.b, m.color.a = 0.0, 1.0, 0.0, 0.3
            m.lifetime = Duration(sec=0, nanosec=500_000_000)

            m_arr.markers.append(m)
            mid += 1

        self.marker_pub.publish(m_arr)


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
