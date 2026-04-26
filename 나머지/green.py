import carla

def set_all_traffic_lights_to_green(client):
    world = client.get_world()
    traffic_lights = world.get_actors().filter('traffic.traffic_light')

    for traffic_light in traffic_lights:
        # 신호등을 항상 초록불로 설정
        traffic_light.set_state(carla.TrafficLightState.Green)

        # 신호 주기를 무한히 유지하도록 설정
        traffic_light.set_green_time(99999.0)

if __name__ == "__main__":
    client = carla.Client('localhost', 2000)
    client.set_timeout(10.0)
    set_all_traffic_lights_to_green(client)

