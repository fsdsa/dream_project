#!/usr/bin/env python3
"""
ROS2 node: Convert global route waypoints into a vehicle-local forward
route, replacing only the segment up to a selected goal with one-shot RRT,
selecting the shortest of 10 trials each time a collision is detected.

Publishes
---------
/local_route         : 최종 로컬 경로 (prefix가 RRT로 대체될 수 있음)
/rrt_debug           : RRT 트리 에지 (Marker.LINE_LIST for best trial)
/route_debug_points  : 충돌점·좌/우 후보·goal 시각화
"""
from __future__ import annotations

import math
import random
from typing import List, Tuple, Optional

import numpy as _np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Header
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseArray, Point
from visualization_msgs.msg import Marker, MarkerArray
from shapely.geometry import Point as ShPoint, LineString

import carla
from dream_msgs.msg import WaypointData, WaypointDataArray


def path_length(path: List[Tuple[float, float]]) -> float:
    return sum(
        math.hypot(path[i+1][0] - path[i][0], path[i+1][1] - path[i][1])
        for i in range(len(path) - 1)
    )

class RRTPlanner:
    class NodeObj:
        def __init__(self, x: float, y: float, parent: Optional['RRTPlanner.NodeObj']=None):
            self.x, self.y, self.parent = x, y, parent

    def __init__(self, start: Tuple[float,float], goal: Tuple[float,float],
                 obstacles: List[ShPoint], bounds: Tuple[Tuple[float,float],Tuple[float,float]],
                 *, max_iter:int=20000, step_size:float=1.0,
                 goal_sample_rate:float=0.7, candidate_dir:Tuple[float,float]=(1.0,0.0),
                 candidate_sample_rate:float=1.0) -> None:
        self.start = RRTPlanner.NodeObj(*start)
        self.goal  = RRTPlanner.NodeObj(*goal)
        self.obstacles = obstacles
        (self.xmin,self.xmax),(self.ymin,self.ymax)=bounds
        self.max_iter,self.step_size = max_iter,step_size
        self.goal_sample_rate = goal_sample_rate
        v = _np.array(candidate_dir,dtype=float)
        self.cand_dir = v/(_np.linalg.norm(v) or 1.0)
        self.cand_rate = candidate_sample_rate
        self.tree = [self.start]
        self.edges:List[Tuple[RRTPlanner.NodeObj,RRTPlanner.NodeObj,bool]]=[]

    def plan(self) -> Optional[List[Tuple[float,float]]]:
        for _ in range(self.max_iter):
            r=random.random()
            if r<self.goal_sample_rate:
                rnd=self.goal
            elif r<self.goal_sample_rate+self.cand_rate:
                d=random.uniform(0.0,self.xmax)
                base=self.cand_dir*d
                perp=_np.array([-self.cand_dir[1],self.cand_dir[0]])
                base+=perp*random.uniform(-d*0.2,d*0.2)
                rnd=RRTPlanner.NodeObj(*base)
            else:
                rnd=RRTPlanner.NodeObj(random.uniform(self.xmin,self.xmax),
                                       random.uniform(self.ymin,self.ymax))
            nearest=min(self.tree,key=lambda n:math.hypot(n.x-rnd.x,n.y-rnd.y))
            theta=math.atan2(rnd.y-nearest.y,rnd.x-nearest.x)
            new=RRTPlanner.NodeObj(nearest.x+self.step_size*math.cos(theta),
                                   nearest.y+self.step_size*math.sin(theta),nearest)
            seg=LineString([(nearest.x,nearest.y),(new.x,new.y)])
            coll=any(obs.intersects(seg) for obs in self.obstacles)
            self.edges.append((nearest,new,coll))
            if coll: continue
            self.tree.append(new)
            if math.hypot(new.x-self.goal.x,new.y-self.goal.y)<self.step_size:
                return self._build_path(new)
        return None

    def _build_path(self,node: 'RRTPlanner.NodeObj')->List[Tuple[float,float]]:
        path=[]
        while node:
            path.append((node.x,node.y))
            node=node.parent
        path.reverse()
        path.append((self.goal.x,self.goal.y))
        return path

class LocalRouteNode(Node):
    def __init__(self)->None:
        super().__init__('local_route_node')
        self.forward_radius=self.declare_parameter('forward_radius',30.0).value
        # subs
        self.create_subscription(WaypointDataArray,'/global_route',self._cb_global_route,10)
        self.create_subscription(Odometry,'/carla/ego_vehicle/odometry',self._cb_odom,50)
        self.create_subscription(PoseArray,'/dbscan_centers',self._cb_centers,10)
        self.create_subscription(WaypointDataArray,'/global_waypoints',self._cb_gwps,10)
        # pubs
        self.pub_local=self.create_publisher(WaypointDataArray,'/local_route',10)
        self.pub_rrt  =self.create_publisher(Marker,'/rrt_debug',1)
        self.pub_dbg  =self.create_publisher(MarkerArray,'/route_debug_points',1)
        # state caches
        self._global_route:Optional[WaypointDataArray]=None
        self._odom:Optional[Odometry]=None
        self._centers:Optional[PoseArray]=None
        self._gwps:Optional[WaypointDataArray]=None
        # CARLA
        self.carla_client=carla.Client('localhost',2000); self.carla_client.set_timeout(2.0)
        self.carla_world=self.carla_client.get_world(); self.debug_lifetime=0.1

    def _cb_global_route(self,msg): self._global_route=msg; self._maybe_pub()
    def _cb_odom(self,msg):        self._odom=msg;        self._maybe_pub()
    def _cb_centers(self,msg):     self._centers=msg
    def _cb_gwps(self,msg):        self._gwps=msg

    def _maybe_pub(self)->None:
        if not (self._global_route and self._odom and self._centers and self._gwps): return
        # ego pose
        p=self._odom.pose.pose; x0,y0=p.position.x,-p.position.y; q=p.orientation
        yaw=-math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        cy,sy=math.cos(-yaw),math.sin(-yaw)
        def to_local(px,py): dx,dy=px-x0,py-y0; return dx*cy-dy*sy,dx*sy+dy*cy
        def to_world(lx,ly): dx=lx*cy+ly*sy; dy=-lx*sy+ly*cy; return x0+dx, -(y0+dy)
        hdr=Header(stamp=self.get_clock().now().to_msg(),frame_id='ego_vehicle')
        local=WaypointDataArray(header=hdr)
        for wp in self._global_route.waypoints:
            dx,dy=wp.x-x0,wp.y-y0; lx,ly=dx*cy-dy*sy,dx*sy+dy*cy
            if lx<0 or math.hypot(lx,ly)>self.forward_radius: continue
            local.waypoints.append(WaypointData(
                id=wp.id,x=lx,y=-ly,z=wp.z,
                yaw=wp.yaw-math.degrees(yaw),
                lane_type=str(wp.lane_type),left_waypoint_id=wp.left_waypoint_id,
                right_waypoint_id=wp.right_waypoint_id,
                next_waypoint_ids=list(wp.next_waypoint_ids),speed=wp.speed))
        # detect collision idx
        coll_idx=next((i for i,lw in enumerate(local.waypoints)
                       if any(math.hypot(lw.x-c.position.x,lw.y-c.position.y)<1.5
                              for c in self._centers.poses)),None)
        if coll_idx is None:
            self.pub_local.publish(local); return
        # determine goal pts
        lw_coll=local.waypoints[coll_idx]
        gw_coll=next((g for g in self._global_route.waypoints if g.id==lw_coll.id),None)
        lid=gw_coll.left_waypoint_id if gw_coll else lw_coll.left_waypoint_id
        rid=gw_coll.right_waypoint_id if gw_coll else lw_coll.right_waypoint_id
        def _g(wid): return (next((g for g in self._global_route.waypoints if g.id==wid),None)
                              or next((g for g in self._gwps.waypoints if g.id==wid),None))
        left_g,right_g=_g(lid),_g(rid)
        left_pt=to_local(left_g.x,left_g.y) if left_g else None
        right_pt=to_local(right_g.x,right_g.y) if right_g else None
        rejoin=None
        for lw2 in local.waypoints[coll_idx+1:]:
            if all(math.hypot(lw2.x-c.position.x,lw2.y-c.position.y)>6.0 for c in self._centers.poses):
                rejoin=(lw2.x,lw2.y); break
        goal=rejoin or left_pt or right_pt or (local.waypoints[-1].x, local.waypoints[-1].y)
        # run 10 RRT trials
        obstacles=[ShPoint(c.position.x,c.position.y).buffer(3.0)
                   for c in self._centers.poses]
        bounds=((-self.forward_radius,self.forward_radius),(0.0,self.forward_radius))
        cand_dir=left_pt or right_pt or goal
        candidates=[]
        for _ in range(10):
            planner=RRTPlanner((0,0),goal,obstacles,bounds,
                                goal_sample_rate=0.7,candidate_dir=cand_dir)
            path=planner.plan()
            if path: candidates.append((path,planner.edges.copy()))
        if candidates:
            best_path,best_edges=min(candidates,key=lambda pe:path_length(pe[0]))
            # integrate best_path
            cut_idx=next((i for i,w in enumerate(local.waypoints)
                          if math.hypot(w.x-best_path[-1][0],w.y-best_path[-1][1])<0.5),len(local.waypoints))
            max_id=max((w.id for w in local.waypoints),default=0)
            new_wps=[WaypointData(id=max_id+1+i,x=float(px), y=float(py),z=0.0,
                        yaw=0.0,lane_type='',left_waypoint_id=0,
                        right_waypoint_id=0,next_waypoint_ids=[],speed=0.0)
                     for i,(px,py) in enumerate(best_path)]
            local.waypoints=new_wps+local.waypoints[cut_idx:]
                        # publish RViz edges
            edge = Marker(header=hdr, ns='rrt_debug', id=0,
                          type=Marker.LINE_LIST, action=Marker.ADD)
            edge.scale.x = 0.05
            edge.color.r = edge.color.g = edge.color.b = 0.5
            edge.color.a = 1.0
            for s, d, _ in best_edges:
                edge.points.append(Point(x=float(s.x), y=float(-s.y), z=0.0))
                edge.points.append(Point(x=float(d.x), y=float(-d.y), z=0.0))
            self.pub_rrt.publish(edge)
            # CARLA edges
            for i in range(len(best_path)-1):
                ws=to_world(*best_path[i]); we=to_world(*best_path[i+1])
                self.carla_world.debug.draw_line(
                    carla.Location(x=ws[0],y=-ws[1],z=0.2),
                    carla.Location(x=we[0],y=-we[1],z=0.2),
                    thickness=0.2,color=carla.Color(255,0,0),life_time=self.debug_lifetime)
        # debug points omitted for brevity
        self.pub_local.publish(local)


def main(args:Optional[List[str]]=None)->None:
    rclpy.init(args=args)
    node=LocalRouteNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__=='__main__': main()

