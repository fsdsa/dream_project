# dream_project

CARLA 시뮬레이터와 ROS 2를 연동해 전역 웨이포인트 생성, A* 기반 전역 경로 계획, 장애물 감지, 로컬 경로 재계획, 차량 제어, RViz 시각화를 실행하는 ROS 2 워크스페이스입니다.

## 구성

- `src/dream`: 실행 노드가 들어 있는 Python ROS 2 패키지입니다.
- `src/dream_msgs`: `WaypointData`, `WaypointDataArray` 커스텀 메시지 패키지입니다.
- `1m`, `4m`, `all_waypoint`, `global_navigation_bag1`, `global_navigation_bag2`: ROS bag 데이터입니다.
- `나머지`: 실험용 스크립트, OpenDRIVE 지도, CSV 웨이포인트 데이터입니다.
- `dbscan.py`, `path_odem.py`, `path_to_rviz.py`, `localrviz.py`: 루트에 남아 있는 실험/시각화 스크립트입니다.

`build`, `install`, `log`, `__pycache__`는 로컬 빌드 산출물이므로 저장소에서는 제외합니다. 필요하면 `colcon build`로 다시 생성합니다.

## 주요 노드

- `waypoint_publisher`: CARLA map에서 웨이포인트를 생성해 `/global_waypoints`로 발행합니다.
- `global_path_publisher`: 웨이포인트 그래프에서 A* 전역 경로를 계산하고 속도 계획을 포함해 `/global_route`로 발행합니다.
- `objectdetect`: LiDAR PointCloud2를 DBSCAN으로 군집화하고 장애물 중심을 `/dbscan_centers`로 발행합니다.
- `localroute`: 전역 경로, 차량 위치, 장애물 중심을 사용해 로컬 경로를 `/local_route`로 발행합니다.
- `pure_pursuit`: `/global_route`와 차량 odometry를 받아 CARLA vehicle control command를 발행합니다.
- `rviz`: 전역 경로 속도 정보를 RViz marker로 시각화합니다.
- `makeobs`: CARLA 월드에 정적/동적 장애물 차량을 생성합니다.
- `stanley`, `rrt`, `open_global_path_publisher`, `open_pure_pursuit`: 대체 제어/경로 계획 실험 노드입니다.

## 필요 환경

- ROS 2 Humble 계열 환경
- CARLA 서버 및 Python API
- `carla_msgs`
- Python 패키지: `numpy`, `scipy`, `pandas`, `scikit-learn`, `shapely`
- ROS 패키지: `rclpy`, `std_msgs`, `sensor_msgs`, `geometry_msgs`, `nav_msgs`, `visualization_msgs`

## 빌드

```bash
cd ~/dream_project
rosdep install --from-paths src --ignore-src -r -y
colcon build
source install/setup.bash
```

## 실행 예시

CARLA 서버가 `localhost:2000`에서 실행 중이어야 합니다.

```bash
ros2 run dream waypoint_publisher
ros2 run dream global_path_publisher
ros2 run dream pure_pursuit
```

여러 노드를 launch 파일로 실행할 수도 있습니다.

```bash
ros2 launch dream launchall.launch.py
```

장애물 및 LiDAR 기반 로컬 경로 실험:

```bash
ros2 run dream makeobs
ros2 run dream objectdetect
ros2 run dream localroute
```

## 데이터

ROS bag 파일은 GitHub 단일 파일 제한인 100MB보다 작지만 저장소 크기를 크게 만듭니다. 이 저장소에는 프로젝트 재현에 필요한 bag 및 CSV/OpenDRIVE 데이터를 포함합니다.
