import csv
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
from visualization_msgs.msg import Marker
from std_msgs.msg import Header
import struct

class WaypointVisualizer(Node):
    def __init__(self):
        super().__init__('waypoint_visualizer')

        # CSV 파일 경로
        self.csv_file = "waypoints.csv"

        # Publisher 설정
        self.pointcloud_publisher = self.create_publisher(PointCloud2, '/waypoints', 10)
        self.marker_publisher = self.create_publisher(Marker, '/waypoints_markers', 10)

        # Timer 설정 (1초 간격으로 퍼블리시)
        self.timer = self.create_timer(1.0, self.publish_waypoints)

    def publish_waypoints(self):
        # CSV 파일 읽기
        points = []
        waypoint_data = []
        try:
            with open(self.csv_file, 'r') as f:
                reader = csv.DictReader(f)
                for i, row in enumerate(reader):
                    if i >= 1500:  # 최대 1000개의 waypoint만 처리
                        break
                    index = int(row['index'])
                    x = float(row['x'])
                    y = -float(row['y'])  # Y 값의 부호 반전 (CARLA 좌표계 기준)
                    z = float(row['z'])
                    points.append([x, y, z])
                    waypoint_data.append((index, x, y, z))
        except FileNotFoundError:
            self.get_logger().error(f"File {self.csv_file} not found.")
            return

        # PointCloud2 메시지 생성
        self.publish_pointcloud(points)

        # Marker 메시지 생성
        self.publish_markers(waypoint_data)

    def publish_pointcloud(self, points):
        # PointCloud2 메시지 생성
        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = 'map'

        fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1)
        ]

        point_cloud = PointCloud2()
        point_cloud.header = header
        point_cloud.height = 1
        point_cloud.width = len(points)
        point_cloud.is_dense = True
        point_cloud.is_bigendian = False
        point_cloud.fields = fields
        point_cloud.point_step = 12  # 3 float32 values (x, y, z)
        point_cloud.row_step = point_cloud.point_step * len(points)
        point_cloud.data = b''.join([struct.pack('fff', *p) for p in points])

        # 퍼블리시
        self.pointcloud_publisher.publish(point_cloud)
        self.get_logger().info(f"Published {len(points)} waypoints to RViz.")

    def publish_markers(self, waypoint_data):
        # Marker 메시지 생성
        for i, (index, x, y, z) in enumerate(waypoint_data):
            marker = Marker()
            marker.header.frame_id = "map"
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = "waypoint_markers"
            marker.id = i
            marker.type = Marker.TEXT_VIEW_FACING
            marker.action = Marker.ADD

            # 위치 설정
            marker.pose.position.x = x
            marker.pose.position.y = y
            marker.pose.position.z = z + 1.0  # 텍스트를 점 위에 표시하기 위해 약간 높임
            marker.pose.orientation.x = 0.0
            marker.pose.orientation.y = 0.0
            marker.pose.orientation.z = 0.0
            marker.pose.orientation.w = 1.0

            # 텍스트 설정 (index 표시)
            marker.text = f"{index}"

            # 크기 설정
            marker.scale.z = 1.0  # 텍스트 크기

            # 색상 설정 (모든 텍스트를 동일한 색으로 표시)
            marker.color.r = 0.0
            marker.color.g = 1.0
            marker.color.b = 0.0
            marker.color.a = 1.0

            # 퍼블리시
            self.marker_publisher.publish(marker)

        self.get_logger().info(f"Published {len(waypoint_data)} markers with indices to RViz.")

def main(args=None):
    rclpy.init(args=args)
    node = WaypointVisualizer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

