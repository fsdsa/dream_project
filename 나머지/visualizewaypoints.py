import carla

def visualize_waypoints(world, waypoints, step=10):
    """
    주어진 waypoints를 CARLA 환경에서 시각화합니다.

    Parameters:
        world (carla.World): CARLA 월드 객체
        waypoints (list): CARLA waypoints 리스트
        step (int): 특정 간격(step)마다 다른 색상으로 표시
    """
    for i, waypoint in enumerate(waypoints):
        color = carla.Color(r=255, g=0, b=0) if i % step == 0 else carla.Color(r=0, g=0, b=255)
        world.debug.draw_string(
            waypoint.transform.location,
            'O',
            draw_shadow=False,
            color=color,
            life_time=120.0,  # 표시 유지 시간(초)
            persistent_lines=True
        )

def main():
    # CARLA 서버에 연결
    client = carla.Client('localhost', 2000)
    client.set_timeout(10.0)

    # 현재 월드와 맵 가져오기
    world = client.get_world()
    map = world.get_map()

    # Waypoint 생성
    waypoint_distance = 200.0  # 간격 설정
    waypoints = map.generate_waypoints(waypoint_distance)
    print(f"Generated {len(waypoints)} waypoints")

    # Waypoint 시각화
    visualize_waypoints(world, waypoints, step=10)

if __name__ == "__main__":
    main()

