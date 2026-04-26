#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import carla
import math
import sys
import time

# import the above two files
from agents.navigation.global_route_planner import GlobalRoutePlanner
from agents.navigation.global_route_planner_dao import GlobalRoutePlannerDAO

def main():
    # 1) CARLA connect
    client = carla.Client("localhost", 2000)
    client.set_timeout(10.0)

    # 2) load map (Town03 or your map)
    world = client.load_world("Town03")
    amap  = world.get_map()

    # 3) create DAO (1m sampling)
    dao = GlobalRoutePlannerDAO(amap, sampling_resolution=1.0)

    # 4) create planner & setup
    grp = GlobalRoutePlanner(dao)
    grp.setup()
    print("GlobalRoutePlanner setup done.")

    # 5) choose start / goal => user modifies these
    #    (If y sign reversed is needed, user can do start_y = -6.2491 etc.)
    start_x, start_y = 200.15,  6.2491
    goal_x,  goal_y  = 167.18, 86.409

    origin= (start_x, start_y)
    destination= (goal_x, goal_y)

    print(f"Searching A* route from {origin} to {destination}...")

    try:
        route_nodes= grp.path_search(origin, destination)
    except Exception as e:
        print("A* path_search failed:", e)
        return

    if len(route_nodes)<2:
        print("No valid route or route is too short.")
        return

    print("Node route:", route_nodes)

    # visualize by debug.draw_string
    i=0
    for idx in range(len(route_nodes)-1):
        n1 = route_nodes[idx]
        xy1= grp._graph.nodes[n1]['vertex']
        loc = carla.Location(x=xy1[0], y=xy1[1], z=0.5)

        color = carla.Color(r=255,g=0,b=0) if (i%2==0) else carla.Color(r=0,g=0,b=255)
        world.debug.draw_string(
            loc,
            text='O',
            draw_shadow=False,
            color=color,
            life_time=120.0,
            persistent_lines=True
        )
        i+=1

    print(f"Visualized {i} waypoints in Carla.")

    # Turn-by-turn plan
    plan= grp.plan_route(origin, destination)
    print("Turn-by-turn plan:", plan)

    print("Press Ctrl+C to quit. Check Carla for debug markers.")
    try:
        while True:
            time.sleep(1.0)
    except KeyboardInterrupt:
        print("Done.")

if __name__=='__main__':
    main()

