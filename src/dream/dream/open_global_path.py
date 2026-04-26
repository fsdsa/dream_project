# global_path_planner.py

import rclpy
from rclpy.node import Node
from std_msgs.msg import Header, Bool
from dream_msgs.msg import WaypointData, WaypointDataArray
import math
import heapq
import carla

class GlobalPathPlanner(Node):
    def __init__(self):
        super().__init__('global_path_planner')

        # CARLA 연결
        client = carla.Client("localhost", 2000)
        client.set_timeout(5.0)
        self.world = client.get_world()
        self.map   = self.world.get_map()

        # 파라미터
        self.wp_resolution    = 1.0
        self.lane_change_cost = 10.0
        self.start_loc        = (245.15, -6.2491)
        self.goal_loc         = (167.18, 86.409)
        self.max_speed        = 20.0
        self.min_speed        = 7.0
        self.a_lat_max        = 2.0
        self.a_acc            = 2.0
        self.a_dec            = 2.0
        self.dt               = 3.0
        self.curv_window      = 7

        # CARLA가 생성한 Waypoint 객체 전체 캐시
        self.all_wps = self.map.generate_waypoints(self.wp_resolution)
        self.wp_map  = {wp.id: wp for wp in self.all_wps}

        # OpenDRIVE 토폴로지로부터 인접 리스트 구축
        self.adj = {}
        for w1, w2 in self.map.get_topology():
            d = w1.transform.location.distance(w2.transform.location)
            self.adj.setdefault(w1.id, []).append((w2.id, d))
        # 차선 변경 엣지 추가
        for wp in self.all_wps:
            loc = wp.transform.location
            if left := wp.get_left_lane():
                dist = loc.distance(left.transform.location)
                self.adj.setdefault(wp.id, []).append((left.id, self.lane_change_cost + dist))
            if right := wp.get_right_lane():
                dist = loc.distance(right.transform.location)
                self.adj[wp.id].append((right.id, self.lane_change_cost + dist))

        # 퍼블리셔
        self.pub_route = self.create_publisher(WaypointDataArray, '/global_route', 10)

        # 퍼블리시 타이머
        self.timer = self.create_timer(self.dt, self.publish_route)
        self.cached_route = None
        self.get_logger().info("GlobalPathPlanner started with OpenDRIVE topology.")

    def publish_route(self):
        # 1) 시작·목표 nearest waypoint 찾기 후 A*
        if self.cached_route is None:
            sid = self.find_nearest_wp(self.start_loc)
            gid = self.find_nearest_wp(self.goal_loc)
            if sid is None or gid is None:
                self.get_logger().error("Start/Goal waypoint not found.")
                return
            self.cached_route = self.a_star(sid, gid)
            self.get_logger().info(f"Route computed: {len(self.cached_route)} points")

        # 2) 속도 계획
        coords = [(self.wp_map[i].transform.location.x,
                   self.wp_map[i].transform.location.y)
                  for i in self.cached_route]
        N = len(coords)

        # 곡률 계산
        curv = [0.0]*N
        for i in range(1, N-1):
            x1,y1 = coords[i-1]; x2,y2 = coords[i]; x3,y3 = coords[i+1]
            a = math.hypot(x2-x1, y2-y1)
            b = math.hypot(x3-x2, y3-y2)
            c = math.hypot(x3-x1, y3-y1)
            s = 0.5*(a+b+c)
            area = math.sqrt(max(s*(s-a)*(s-b)*(s-c),0.0))
            curv[i] = 0.0 if area<1e-6 else 4*area/(a*b*c)
        if N>2:
            curv[0] = curv[1]
            curv[-1] = curv[-2]

        # 미래 곡률
        curv_ff = [
            sum(curv[i:min(i+self.curv_window, N)]) /
            (min(i+self.curv_window, N) - i)
            for i in range(N)
        ]

        # 제동거리
        dists = [0.0]*N
        total = 0.0
        for i in range(N-2, -1, -1):
            total += math.hypot(coords[i+1][0]-coords[i][0],
                                coords[i+1][1]-coords[i][1])
            dists[i] = total

        # 속도 맵핑
        speeds = [self.max_speed]*N
        for i in range(N):
            v_lat = math.sqrt(self.a_lat_max/(curv[i]+1e-6))
            v_ff  = math.sqrt(self.a_lat_max/(curv_ff[i]+1e-6))
            v_brk = math.sqrt(2*self.a_dec*dists[i])
            speeds[i] = max(self.min_speed,
                            min(self.max_speed, v_lat, v_ff, v_brk))

        # 가·감속 제한
        for i in range(1, N):
            speeds[i] = min(speeds[i], speeds[i-1] + self.a_acc * self.dt)
        for i in range(N-2, -1, -1):
            speeds[i] = min(speeds[i], speeds[i+1] + self.a_dec * self.dt)

        # 스무딩 (이동 평균)
        window = 5
        half   = window // 2
        smoothed = [
            sum(speeds[max(0, i-half):min(N, i+half+1)]) /
            (min(N, i+half+1) - max(0, i-half))
            for i in range(N)
        ]
        speeds = smoothed

        # 3) 메시지 퍼블리시
        route = WaypointDataArray()
        route.header = Header()
        route.header.stamp     = self.get_clock().now().to_msg()
        route.header.frame_id  = "map"
        for wp_id, v in zip(self.cached_route, speeds):
            wp  = self.wp_map[wp_id]
            loc = wp.transform.location
            rot = wp.transform.rotation
            msg = WaypointData()
            msg.id    = wp_id
            msg.x     = float(loc.x)
            msg.y     = float(loc.y)
            msg.z     = float(loc.z)
            msg.yaw   = float(rot.yaw)
            msg.speed = float(v)
            route.waypoints.append(msg)

        self.pub_route.publish(route)
        self.get_logger().info(f"Published route ({N} pts)")

    def a_star(self, start, goal):
        open_list = [(0.0, 0, start, 0.0, None)]
        came_from = {}
        g_score   = {start: 0.0}
        closed    = set()
        cnt       = 0

        while open_list:
            f, _, cur, g, par = heapq.heappop(open_list)
            if cur in closed:
                continue
            closed.add(cur)
            came_from[cur] = par

            # goal check
            xg, yg = self.goal_loc
            xc = self.wp_map[cur].transform.location.x
            yc = self.wp_map[cur].transform.location.y
            if math.hypot(xc - xg, yc - yg) < self.wp_resolution:
                return self.reconstruct_path(came_from, cur)

            for nbr, cost in self.adj.get(cur, []):
                if nbr in closed:
                    continue
                tg = g + cost
                if tg < g_score.get(nbr, float('inf')):
                    g_score[nbr] = tg
                    cnt += 1
                    # heuristic
                    x2 = self.wp_map[nbr].transform.location.x
                    y2 = self.wp_map[nbr].transform.location.y
                    h  = math.hypot(x2 - xg, y2 - yg)
                    heapq.heappush(open_list, (tg + h, cnt, nbr, tg, cur))

        return []

    def reconstruct_path(self, cf, cur):
        path = [cur]
        while cf[cur] is not None:
            cur = cf[cur]
            path.append(cur)
        return list(reversed(path))

    def find_nearest_wp(self, loc):
        x, y = loc
        best = float('inf')
        bid  = None
        for wp in self.all_wps:
            dx = wp.transform.location.x - x
            dy = wp.transform.location.y - y
            d  = math.hypot(dx, dy)
            if d < best:
                best = d
                bid  = wp.id
        return bid

def main(args=None):
    rclpy.init(args=args)
    node = GlobalPathPlanner()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

