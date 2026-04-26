#!/usr/bin/env python3

import math
import heapq
import carla
import rclpy
from rclpy.node import Node
from std_msgs.msg import Header, Bool
from dream_msgs.msg import WaypointData, WaypointDataArray

class AStarForward4m(Node):
    def __init__(self):
        super().__init__('global_path_planner')
        # 한 번만 처리 플래그
        self.received_once = False

        # 구독 및 퍼블리셔 설정
        self.sub_wp    = self.create_subscription(
            WaypointDataArray,
            '/global_waypoints',
            self.on_waypoints,
            10
        )
        self.pub_route = self.create_publisher(
            WaypointDataArray,
            '/global_route',
            10
        )
        self.done_pub  = self.create_publisher(
            Bool,
            '/global_waypoints_done',
            10
        )

        # 내부 변수 초기화
        self.wp_dict          = {}
        self.lane_change_cost = 10.0
        self.start_loc        = (237.1, -61.6, 0.0)
        self.goal_loc         = (167.18, 86.4, 0.0)
        self.cached_route     = None

        # 속도 계획 파라미터
        self.max_speed = 20.0     # m/s
        self.min_speed = 7.0      # m/s
        self.a_lat_max = 2.0      # m/s² (횡가속도 한계)
        self.a_acc     = 2.0      # m/s² (종가속도 한계)
        self.a_dec     = 2.0      # m/s² (종감속도 한계)
        self.dt        = 3.0      # s (퍼블리시 인터벌)

        # 미래 곡률 고려 윈도우 크기
        self.curv_window = 7

        # 경로 퍼블리시 타이머
        self.timer = self.create_timer(self.dt, self.publish_route)
        self.get_logger().info("AStarForward4m node started.")

        # CARLA 디버그 드로잉
        client = carla.Client("localhost", 2000)
        client.set_timeout(5.0)
        self.world = client.get_world()
        self.debug = self.world.debug

        # 이웃 탐색 파라미터
        self.forward_dist_threshold      = 2.0
        self.forward_angle_threshold_deg = 10.0

    def on_waypoints(self, msg: WaypointDataArray):
        """전역 웨이포인트 수신 (한 번만 처리)"""
        if self.received_once:
            return
        self.received_once = True

        # 수신된 웨이포인트 캐싱
        self.wp_dict.clear()
        for w in msg.waypoints:
            self.wp_dict[w.id] = {
                'x': w.x,
                'y': w.y,
                'z': w.z,
                'yaw': w.yaw,
                'lane_type': w.lane_type,
                'left_id': w.left_waypoint_id or None,
                'right_id': w.right_waypoint_id or None,
                'next_ids': list(w.next_waypoint_ids)
            }
        self.get_logger().info(f"Received {len(self.wp_dict)} waypoints.")

        # 완료 신호 퍼블리시
        done = Bool()
        done.data = True
        self.done_pub.publish(done)

    def publish_route(self):
        """A* 경로 생성, 곡률/미래곡률 기반 속도 플래닝, smoothing, 퍼블리시"""
        if not self.wp_dict:
            self.get_logger().warn("No waypoint data yet.")
            return

        # 1) 최초 A* 경로 계산
        if self.cached_route is None:
            start_id = self.find_nearest_wp(self.start_loc)
            goal_id  = self.find_nearest_wp(self.goal_loc)
            if start_id is None or goal_id is None:
                self.get_logger().error("Start/Goal waypoint not found.")
                return
            self.cached_route = self.a_star(start_id, goal_id)
            if not self.cached_route:
                self.get_logger().warn("No route found by A*.")
                return
            self.get_logger().info(f"Route computed: {len(self.cached_route)} points")

        # 2) 좌표 리스트 및 곡률 계산
        coords = [(self.wp_dict[r]['x'], self.wp_dict[r]['y']) for r in self.cached_route]
        N = len(coords)
        curv = [0.0] * N
        for i in range(1, N-1):
            x1, y1 = coords[i-1]
            x2, y2 = coords[i]
            x3, y3 = coords[i+1]
            a = math.hypot(x2-x1, y2-y1)
            b = math.hypot(x3-x2, y3-y2)
            c = math.hypot(x3-x1, y3-y1)
            s = 0.5 * (a + b + c)
            area = math.sqrt(max(s*(s-a)*(s-b)*(s-c), 0.0))
            curv[i] = 0.0 if area < 1e-6 else (4 * area) / (a * b * c)
        if N > 2:
            curv[0] = curv[1]
            curv[-1] = curv[-2]

        # 3) 미래 곡률(windowed average)
        curv_ff = [0.0] * N
        for i in range(N):
            end = min(i + self.curv_window, N)
            curv_ff[i] = sum(curv[i:end]) / (end - i)

        # 4) 브레이킹 거리 계산
        dists = [0.0] * N
        total = 0.0
        for i in range(N-2, -1, -1):
            dx = coords[i+1][0] - coords[i][0]
            dy = coords[i+1][1] - coords[i][1]
            total += math.hypot(dx, dy)
            dists[i] = total
        dists[-1] = 0.0

        # 5) 초기 속도 매핑
        speeds = [self.max_speed] * N
        for i in range(N):
            v_lat = math.sqrt(self.a_lat_max / (curv[i] + 1e-6))
            v_ff  = math.sqrt(self.a_lat_max / (curv_ff[i] + 1e-6))
            v_brk = math.sqrt(2 * self.a_dec * dists[i])
            v = min(self.max_speed, v_lat, v_ff, v_brk)
            speeds[i] = max(self.min_speed, v)

        # 6) 순방향 가속도 제한
        for i in range(1, N):
            speeds[i] = min(speeds[i], speeds[i-1] + self.a_acc * self.dt)

        # 7) 역방향 감속도 제한
        for i in range(N-2, -1, -1):
            speeds[i] = min(speeds[i], speeds[i+1] + self.a_dec * self.dt)

        # 8) 속도 스무딩
        window = 5
        half = window // 2
        smoothed = [0.0] * N
        for i in range(N):
            start = max(0, i - half)
            end = min(N, i + half + 1)
            smoothed[i] = sum(speeds[start:end]) / (end - start)
        speeds = smoothed

        # 9) 메시지 퍼블리시
        route_msg = WaypointDataArray()
        route_msg.header = Header(stamp=self.get_clock().now().to_msg(), frame_id="map")
        for rid, v in zip(self.cached_route, speeds):
            d = self.wp_dict[rid]
            wp = WaypointData(
                id=rid,
                x=d['x'], y=d['y'], z=d['z'], yaw=d['yaw'],
                lane_type=d['lane_type'],
                left_waypoint_id=d['left_id'] or 0,
                right_waypoint_id=d['right_id'] or 0,
                next_waypoint_ids=d['next_ids'],
                speed=float(v)
            )
            route_msg.waypoints.append(wp)
        self.pub_route.publish(route_msg)
        self.get_logger().info(f"Published route with smoothed speeds ({N} points)")

    # 이하 a_star, reconstruct_path, get_neighbors, distance_wp, heading_diff, find_nearest_wp 그대로 유지

    def a_star(self, start, goal):
        open_list = []
        heapq.heappush(open_list, (0.0, 0, start, 0.0, None))
        closed_set, came_from, g_score = set(), {}, {start: 0.0}
        cnt = 0
        while open_list:
            f, _, cur, g, par = heapq.heappop(open_list)
            if cur in closed_set:
                continue
            closed_set.add(cur)
            came_from[cur] = par
            if self.distance_wp(cur, goal) < self.forward_dist_threshold:
                return self.reconstruct_path(came_from, cur)
            for nbr, cost in self.get_neighbors(cur):
                if nbr in closed_set:
                    continue
                tg = g + cost
                if tg < g_score.get(nbr, float('inf')):
                    g_score[nbr] = tg
                    cnt += 1
                    heapq.heappush(open_list, (tg + self.distance_wp(nbr, goal), cnt, nbr, tg, cur))
        return []

    def reconstruct_path(self, cf, cur):
        path = [cur]
        while cf.get(cur) is not None:
            cur = cf[cur]
            path.append(cur)
        path.reverse()
        return path

    def get_neighbors(self, wp):
        neigh = []
        c = self.wp_dict[wp]
        cx, cy, cyaw = c['x'], c['y'], c['yaw']
        max_yaw_diff = 90.0
        def yaw_diff(a, b):
            d = (a - b + 180.0) % 360.0 - 180.0
            return abs(d)
        for wid, d in self.wp_dict.items():
            if wid == wp or d['lane_type'] != c['lane_type']:
                continue
            if yaw_diff(cyaw, d['yaw']) >= max_yaw_diff:
                continue
            dx, dy = d['x'] - cx, d['y'] - cy
            if abs(dx) > self.forward_dist_threshold or abs(dy) > self.forward_angle_threshold_deg:
                continue
            dist = math.hypot(dx, dy)
            if dist <= self.forward_dist_threshold and self.heading_diff(cx, cy, cyaw, d['x'], d['y']) <= self.forward_angle_threshold_deg:
                neigh.append((wid, dist))
        for side in ['left_id', 'right_id']:
            sid = c.get(side)
            if sid and sid in self.wp_dict:
                d2 = self.wp_dict[sid]
                if yaw_diff(cyaw, d2['yaw']) < max_yaw_diff:
                    neigh.append((sid, self.lane_change_cost + self.distance_wp(wp, sid)))
        return neigh

    def distance_wp(self, i, j):
        a = self.wp_dict.get(i)
        b = self.wp_dict.get(j)
        if a and b:
            return math.dist((a['x'], a['y']), (b['x'], b['y']))
        return float('inf')

    def heading_diff(self, cx, cy, yaw, nx, ny):
        dx, dy = nx - cx, ny - cy
        if abs(dx) < 1e-6 and abs(dy) < 1e-6:
            return 0.0
        ry = math.radians(yaw)
        fv = (math.cos(ry), math.sin(ry))
        dot = fv[0]*dx + fv[1]*dy
        mag = math.hypot(dx, dy)
        return math.degrees(math.acos(max(-1.0, min(1.0, dot/(mag + 1e-9)))))

    def find_nearest_wp(self, loc):
        tx, ty, _ = loc
        md, nid = float('inf'), None
        for wid, d in self.wp_dict.items():
            dist = math.hypot(tx - d['x'], ty - d['y'])
            if dist < md:
                md, nid = dist, wid
        return nid


def main(args=None):
    rclpy.init(args=args)
    node = AStarForward4m()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

