cmake_minimum_required(VERSION 3.16)
project(evtol_sim_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/GnssObservation.msg" "msg/GnssObservations.msg"
  "msg/DifferentialGnssObservation.msg" "msg/DifferentialGnssObservations.msg"
  "msg/FiveGLink.msg" "msg/FiveGObservations.msg"
  DEPENDENCIES std_msgs geometry_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
