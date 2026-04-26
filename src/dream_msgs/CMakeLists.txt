cmake_minimum_required(VERSION 3.8)
project(dream_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

# 메시지 파일 목록을 변수로 설정 (경로는 package.xml이 있는 폴더 기준)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/WaypointData.msg"
  "msg/WaypointDataArray.msg"
  DEPENDENCIES std_msgs
)

ament_package()

