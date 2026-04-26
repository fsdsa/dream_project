#!/usr/bin/env python3

import os
import sys
import time
import math
import pandas as pd
import carla

# -----------------------------------------------------------------------------
# Utility: clamp value between lo and hi
# -----------------------------------------------------------------------------

def clamp(v, lo, hi):
    return max(lo, min(hi, v))

# -----------------------------------------------------------------------------
# 1) 정적 장애물 스폰 함수
# -----------------------------------------------------------------------------

def spawn_static_vehicle(client, location, yaw=0.0, model='vehicle.tesla.model3'):
    world = client.get_world()
    bp_list = world.get_blueprint_library().filter(model)
    if not bp_list:
        raise RuntimeError(f"Blueprint '{model}' not found")
    bp = bp_list[0]
    transform = carla.Transform(
        carla.Location(*location),
        carla.Rotation(yaw=yaw)
    )
    vehicle = world.try_spawn_actor(bp, transform)
    if vehicle is None:
        raise RuntimeError(f"Static spawn failed at {location}")
    vehicle.set_simulate_physics(True)
    vehicle.set_autopilot(False)
    vehicle.apply_control(carla.VehicleControl(hand_brake=True))
    print(f"[Static] id={vehicle.id}, model={model}, loc={location}")
    return vehicle

# -----------------------------------------------------------------------------
# 2) 바리케이드 스폰 함수
# -----------------------------------------------------------------------------

def spawn_barricade_vehicle(client, location, yaw=0.0, model='vehicle.carlamotors.firetruck'):
    return spawn_static_vehicle(client, location, yaw, model)

# -----------------------------------------------------------------------------
# 3) CSV 경로 무한 반복 추종 동적 차량
# -----------------------------------------------------------------------------

def follow_waypoints_loop(client,
                          csv_path: str,
                          model: str = 'vehicle.audi.tt',
                          target_speed: float = 10.0,
                          waypoint_threshold: float = 2.0):
    world = client.get_world()
    settings = world.get_settings()
    if not settings.synchronous_mode:
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = 0.05
        world.apply_settings(settings)

    if not os.path.isfile(csv_path):
        raise RuntimeError(f"No such file: {csv_path}")
    df = pd.read_csv(csv_path)
    if df.empty:
        raise RuntimeError(f"Empty CSV: {csv_path}")

    x0, y0 = df.iloc[0][['x','y']]
    spawn_loc = carla.Location(x=x0, y=-y0, z=2.0)
    spawn_rot = carla.Rotation(yaw=0.0)
    blueprint = world.get_blueprint_library().filter(model)[0]
    vehicle = world.try_spawn_actor(
        blueprint, carla.Transform(spawn_loc, spawn_rot)
    )
    if vehicle is None:
        raise RuntimeError("Dynamic spawn failure")

    waypoints = list(zip(df['x'], df['y']))
    n_wp = len(waypoints)
    wp_index = 0
    print(f"[Dynamic·Loop] starting {n_wp} points at speed={target_speed} m/s")

    while True:
        world.tick()
        trans = vehicle.get_transform()
        loc = trans.location
        yaw_rad = math.radians(trans.rotation.yaw)

        tx, ty = waypoints[wp_index]
        ty = -ty
        dx, dy = tx - loc.x, ty - loc.y
        dist = math.hypot(dx, dy)

        if dist < waypoint_threshold:
            wp_index = (wp_index + 1) % n_wp
            continue

        desired_yaw = math.atan2(dy, dx)
        error = (desired_yaw - yaw_rad + math.pi) % (2*math.pi) - math.pi
        steer = clamp(error, -1.0, 1.0)

        vel = vehicle.get_velocity()
        speed = math.hypot(vel.x, vel.y)
        throttle = clamp((target_speed - speed) * 0.2, 0.0, 1.0)

        control = carla.VehicleControl(throttle=throttle, steer=steer, brake=0.0)
        vehicle.apply_control(control)

# -----------------------------------------------------------------------------
# 메인 로직
# -----------------------------------------------------------------------------

def main():
    client = carla.Client('localhost', 2000)
    client.set_timeout(10.0)

    csv_path = '/home/yubin/dream_project/src/dream/dream/waypoints_filtered.csv'
    print(f'[DEBUG] using CSV at: {csv_path}')

    spawned = []
    for loc, yaw, model in [
        ((187.9, -2.7, 2.0), 180.0, 'vehicle.tesla.model3'),
        ((120.1, -3.2, 2.0), 180.0, 'vehicle.tesla.model3'),
        ((95.9, 8.3, 2.0), 180.0, 'vehicle.tesla.model3'),
        ((167.6, 9.2, 2.0), 180.0, 'vehicle.tesla.model3'),
        ((234.0, 2.0, 2.0), 180.0, 'vehicle.carlamotors.firetruck'),
        ((244.0, 2.0, 2.0), 180.0, 'vehicle.carlamotors.firetruck'),
        ((224.0, 2.0, 2.0), 180.0, 'vehicle.carlamotors.firetruck'),
    ]:
        try:
            v = spawn_static_vehicle(client, loc, yaw=yaw, model=model)
            spawned.append(v)
        except Exception as e:
            print(f"Warning: failed to spawn static vehicle at {loc}: {e}")

    try:
        follow_waypoints_loop(
            client,
            csv_path=csv_path,
            model='vehicle.audi.tt',
            target_speed=5.0,
            waypoint_threshold=1.0
        )
    except Exception as e:
        print(f"Error during dynamic follow: {e}")
    finally:
        time.sleep(1.0)
        actors = {v.id: v for v in spawned}
        for a in client.get_world().get_actors().filter('vehicle.*'):
            actors[a.id] = a
        for a in actors.values():
            try:
                a.destroy()
            except Exception as e:
                print(f"Failed to destroy actor {a.id}: {e}")
        print("모든 장애물 제거 완료")

if __name__ == '__main__':
    main()

