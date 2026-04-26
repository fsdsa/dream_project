import carla

def main():
    client = carla.Client('localhost', 2000)
    client.set_timeout(10.0)

    # 맵 로드
    world = client.load_world('Town03_Opt')

    # 건물 제거
    world.unload_map_layer(carla.MapLayer.Buildings)

    print("Buildings layer has been removed.")

if __name__ == "__main__":
    main()

