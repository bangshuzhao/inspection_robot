cmake_minimum_required(VERSION 3.8)
project(robot_bringup)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(yhs_can_interfaces REQUIRED)

add_executable(lidar_self_filter src/self_filter.cpp)
ament_target_dependencies(lidar_self_filter rclcpp sensor_msgs)
target_link_libraries(lidar_self_filter Eigen3::Eigen)

add_executable(cmd_vel_converter src/cmd_vel_to_ctrl_cmd.cpp)
target_compile_features(cmd_vel_converter PRIVATE cxx_std_17)
ament_target_dependencies(cmd_vel_converter rclcpp geometry_msgs yhs_can_interfaces)

install(TARGETS lidar_self_filter cmd_vel_converter DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS src/drift_corrector.py DESTINATION lib/${PROJECT_NAME} RENAME drift_corrector)
install(FILES src/drift_corrector.py DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS src/bbs_localizer.py DESTINATION lib/${PROJECT_NAME} RENAME bbs_localizer)
install(DIRECTORY config launch model DESTINATION share/${PROJECT_NAME})
ament_package()
