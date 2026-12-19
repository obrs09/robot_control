cmake_minimum_required(VERSION 3.8)
project(lab6_fk)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME} "srv/ComputeFK.srv")

install(PROGRAMS scripts/compute_fk.py DESTINATION lib/${PROJECT_NAME} RENAME compute_fk)
install(FILES scripts/lite6_fk.py DESTINATION lib/${PROJECT_NAME})

ament_export_dependencies(rosidl_default_runtime)
ament_package()
