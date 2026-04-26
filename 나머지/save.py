import carla
import pandas as pd

def main():
    # 1) CARLA 클라이언트 연결 및 월드/맵 가져오기
    client = carla.Client('localhost', 2000)
    client.set_timeout(10.0)
    world  = client.get_world()
    carla_map = world.get_map()

    # 2) 이미 스폰된 차량 찾기
    actor_list = world.get_actors().filter('vehicle.*')
    if not actor_list:
        raise RuntimeError("No vehicles found in the world!")
    vehicle = actor_list[0]  # 필요에 따라 인덱스 조정 또는 role_name 필터링

    # 3) Waypoint 기록용 리스트 준비
    recorded_waypoints = []

    # 4) 틱마다 호출될 콜백 함수 정의
    def record_current_waypoint(snapshot):
        loc = vehicle.get_location()
        wp  = carla_map.get_waypoint(loc,
                                     project_to_road=True,
                                     lane_type=carla.LaneType.Driving)
        recorded_waypoints.append((
            wp.transform.location.x,
            wp.transform.location.y,
            wp.transform.location.z
        ))

    # 5) 틱 리스너 등록
    world.on_tick(record_current_waypoint)


    # 7) 시뮬레이션 틱 수만큼 대기하며 Waypoint 기록
    num_ticks = 2000  # 기록할 틱 수
    for _ in range(num_ticks):
        world.wait_for_tick()

    # 8) pandas DataFrame으로 변환 후 CSV 저장
    df = pd.DataFrame(recorded_waypoints, columns=['x', 'y', 'z'])
    output_path = 'waypoints.csv'
    df.to_csv(output_path, index=False)
    print(f"Saved {len(df)} waypoints to {output_path}")

if __name__ == "__main__":
    main()

