import carla
import time

def inspect_waypoint(wp, step=4.0):
    print("----- Waypoint 정보 -----")
    print("Waypoint ID:", wp.id)
    print("위치:", wp.transform.location)
    print("  x:", wp.transform.location.x)
    print("  y:", wp.transform.location.y)
    print("  z:", wp.transform.location.z)
    print("회전:", wp.transform.rotation)
    print("차선 타입:", wp.lane_type)
    
    left_wp = wp.get_left_lane()
    if left_wp:
        print("왼쪽 차선 waypoint ID:", left_wp.id)
    else:
        print("왼쪽 차선 없음")
        
    right_wp = wp.get_right_lane()
    if right_wp:
        print("오른쪽 차선 waypoint ID:", right_wp.id)
    else:
        print("오른쪽 차선 없음")
    
    next_wps = wp.next(step)
    if next_wps:
        print(f"앞으로 {step}m 이동했을 때의 waypoint:")
        for n in next_wps:
            print("   ID:", n.id, "위치:", n.transform.location)
    else:
        print(f"{step}m 앞의 waypoint 없음")
    print("--------------------------\n")

def main():
    client = carla.Client('localhost', 2000)
    client.set_timeout(10.0)
    world = client.get_world()
    carla_map = world.get_map()
    
    # generate_waypoints를 사용해 일정 간격으로 waypoint들을 가져옴 (여기서는 4.0미터 간격)
    waypoints = carla_map.generate_waypoints(4.0)
    
    # 하드코딩한 waypoint id (원하는 id로 변경하세요)
    hardcoded_wp_id = 426046572509032882
    
    # waypoint 목록에서 하드코딩한 id에 해당하는 waypoint 검색
    selected_wp = None
    for wp in waypoints:
        if wp.id == hardcoded_wp_id:
            selected_wp = wp
            break
            
    if selected_wp:
        inspect_waypoint(selected_wp, step=4.0)
    else:
        print(f"Waypoint id {hardcoded_wp_id}에 해당하는 waypoint가 생성된 목록에 없습니다.")
    
    time.sleep(5)

if __name__ == '__main__':
    main()

