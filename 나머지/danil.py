#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import carla
import math
import heapq
import time

class AStarLaneChanger:
    """
    A simpler demonstration of A* that:
     - Node = Carla Waypoint
     - Edges:
       1) same-lane forward step => cost = actual distance
       2) lane-change => "diagonal" approach:
         * lane_wp => lane_wp.next( diag_step ) => diagonal waypoint
         * cost = lane_change_cost + distance
    We add a tie-breaker (counter) => (f, counter, w_id, waypoint, g, parent)
    """

    def __init__(self, carla_map, 
                 step_distance=4.0, 
                 lane_change_cost=1.2,
                 diagonal_step=4.0):
        """
        carla_map         : carla.Map
        step_distance     : forward step on same lane
        lane_change_cost  : base cost for lane change
        diagonal_step     : how far forward to go on lane-changed waypoint
        """
        self.map = carla_map
        self.step = step_distance
        self.lane_change_cost = lane_change_cost
        self.diagonal_step = diagonal_step
        self.counter = 0  # tie-breaker

    def plan_route(self, start_loc, goal_loc):
        # 1) localize
        start_wp = self.map.get_waypoint(
            start_loc, project_to_road=True, lane_type=carla.LaneType.Driving)
        goal_wp  = self.map.get_waypoint(
            goal_loc,  project_to_road=True, lane_type=carla.LaneType.Driving)

        if not start_wp or not goal_wp:
            print("[ERROR] Could not localize start or goal => return [].")
            return []

        # 2) A* data
        open_list = []  # (f, counter, w_id, wp, g, parent)
        closed_set = set()
        parent_dict = dict()
        g_dict = dict()

        s_id = start_wp.id
        g_dict[s_id] = 0.0
        f_start = self.heuristic(start_wp, goal_wp)

        self.counter += 1
        heapq.heappush(open_list, (f_start, self.counter, s_id, start_wp, 0.0, None))

        # 3) main loop
        while open_list:
            f_cur, _, c_id, c_wp, g_cur, p_wp = heapq.heappop(open_list)
            if c_id in closed_set:
                continue
            closed_set.add(c_id)
            parent_dict[c_id] = p_wp

            # goal check
            dist_goal = c_wp.transform.location.distance(goal_wp.transform.location)
            if dist_goal < self.step:
                return self.reconstruct_path(c_wp, parent_dict)

            # expand neighbors
            for nxt_wp, cost_edge in self.get_neighbors(c_wp):
                n_id = nxt_wp.id
                if n_id in closed_set:
                    continue
                g_new = g_cur + cost_edge
                old_g = g_dict.get(n_id, None)
                if (old_g is None) or (g_new < old_g):
                    g_dict[n_id] = g_new
                    f_new = g_new + self.heuristic(nxt_wp, goal_wp)
                    self.counter += 1
                    heapq.heappush(open_list, (f_new, self.counter, n_id, nxt_wp, g_new, c_wp))

        print("[WARN] No path found. return [].")
        return []

    def reconstruct_path(self, current_wp, parent_dict):
        route = []
        wp = current_wp
        while wp is not None:
            route.append(wp)
            wp = parent_dict.get(wp.id, None)
        route.reverse()
        return route

    def get_neighbors(self, wp):
        """
        1) same-lane forward => cost= actual distance
        2) diagonal lane-change:
           - left_wp or right_wp => next(diagonal_step) => cost= lane_change_cost + distance
        """
        neighbors = []

        # (1) same-lane forward
        next_wps = wp.next(self.step)
        for w in next_wps:
            dist = wp.transform.location.distance(w.transform.location)
            neighbors.append( (w, dist) )

        # (2) diagonal lane-change
        #    - get_left_lane(), get_right_lane()
        #    - from that lane waypoint => next(diagonal_step)
        #    - cost = lane_change_cost + diagonal distance
        left_wp  = wp.get_left_lane()
        right_wp = wp.get_right_lane()

        # function to add diagonal next
        def add_diagonal_neighbors(lane_wp):
            if lane_wp and lane_wp.lane_type == carla.LaneType.Driving:
                diag_wps = lane_wp.next(self.diagonal_step)
                if diag_wps:
                    for diag_wp in diag_wps:
                        # total cost = lane_change_cost + distance
                        d = lane_wp.transform.location.distance(diag_wp.transform.location)
                        cost_edge = self.lane_change_cost + d
                        neighbors.append( (diag_wp, cost_edge) )

        add_diagonal_neighbors(left_wp)
        add_diagonal_neighbors(right_wp)

        return neighbors

    def heuristic(self, wp_a, wp_b):
        ax, ay = wp_a.transform.location.x, wp_a.transform.location.y
        bx, by = wp_b.transform.location.x, wp_b.transform.location.y
        return math.sqrt((ax-bx)**2 + (ay-by)**2)

def main():
    client = carla.Client("localhost", 2000)
    client.set_timeout(5.0)

    world = client.load_world("Town03")# 맵은 여기서 바꾸기
    carla_map = world.get_map()

    # step_distance=2 => same-lane forward = ~2m
    # lane_change_cost=1.2
    # diagonal_step=2 => lane-change => left_wp.next(2m) => "diagonal" effect
    planner = AStarLaneChanger(
        carla_map,
        step_distance=4.0,
        lane_change_cost=2.0,
        diagonal_step=4.0
    )

    start_loc = carla.Location(x=216.15,  y=-6.2491, z=0.0) # 시작점 둘 다 y좌표 반대로 해야함
    goal_loc  = carla.Location(x=167.18, y=86.409, z=0.0) # 목표점

    route_wps = planner.plan_route(start_loc, goal_loc)
    print("Route waypoints:", len(route_wps))

    if not route_wps:
        print("No route found. done.")
        return

    # visualize
    i=0
    for wp in route_wps:
        color = carla.Color(r=0,g=0,b=255)
        world.debug.draw_string(
            wp.transform.location + carla.Location(z=0.5),
            text='O',
            draw_shadow=False,
            color=color,
            life_time=120.0,
            persistent_lines=True
        )
        i+=1

    # Mark start
    world.debug.draw_string(
        start_loc + carla.Location(z=3.0),
        'Start',
        draw_shadow=False,
        color=carla.Color(r=255,g=0,b=0),
        life_time=120.0,
        persistent_lines=True
    )

    # Mark goal
    world.debug.draw_string(
        goal_loc + carla.Location(z=3.0),
        'Goal',
        draw_shadow=False,
        color=carla.Color(r=255,g=0,b=0),
        life_time=120.0,
        persistent_lines=True
    )

    print("Press Ctrl+C to exit.")
    try:
        while True:
            time.sleep(1.0)
    except KeyboardInterrupt:
        print("Done.")

if __name__=="__main__":
    main()

