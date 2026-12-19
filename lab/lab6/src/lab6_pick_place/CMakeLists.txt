cmake_minimum_required(VERSION 3.8)
project(lab6_pick_place)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/PickPlace.action"
  "msg/CubeDetection.msg"
  DEPENDENCIES geometry_msgs std_msgs)

install(PROGRAMS scripts/pick_place_server.py DESTINATION lib/${PROJECT_NAME} RENAME pick_place_server)
install(PROGRAMS scripts/stereo_cube_world_manual.py DESTINATION lib/${PROJECT_NAME} RENAME stereo_cube_world_manual)
install(FILES scripts/grasp_geometry.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_export_dependencies(rosidl_default_runtime)
ament_package()
