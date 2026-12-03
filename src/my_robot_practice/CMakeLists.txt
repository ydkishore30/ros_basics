cmake_minimum_required(VERSION 3.8)
project(my_robot_practice)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(my_robot_interfaces REQUIRED)
find_package(std_srvs REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(urdf REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)

add_executable(hello_node src/hello_node.cpp)

ament_target_dependencies(hello_node rclcpp std_msgs)
install(TARGETS hello_node DESTINATION lib/${PROJECT_NAME})


add_executable(battery_node src/battery.cpp)
ament_target_dependencies(battery_node rclcpp my_robot_interfaces std_srvs)
install(TARGETS battery_node DESTINATION lib/${PROJECT_NAME})

add_executable(battery_monitor src/battery_monitor.cpp)
ament_target_dependencies(battery_monitor rclcpp my_robot_interfaces)
install(TARGETS battery_monitor DESTINATION lib/${PROJECT_NAME})

add_executable(battery_client src/battery_client.cpp)
ament_target_dependencies(battery_client rclcpp my_robot_interfaces)
install(TARGETS battery_client DESTINATION lib/${PROJECT_NAME})

add_executable(count_listener src/count_listener.cpp)
ament_target_dependencies(count_listener rclcpp std_msgs)
install(TARGETS count_listener DESTINATION lib/${PROJECT_NAME})

add_executable(charger_server src/charger_server.cpp)
ament_target_dependencies(charger_server rclcpp my_robot_interfaces rclcpp_action)
install(TARGETS charger_server DESTINATION lib/${PROJECT_NAME})

add_executable(charger_client src/charger_client.cpp)
ament_target_dependencies(charger_client rclcpp my_robot_interfaces rclcpp_action)
install(TARGETS charger_client DESTINATION lib/${PROJECT_NAME})

add_executable(temperature_sensor src/temperature_sensor.cpp)
ament_target_dependencies(temperature_sensor rclcpp my_robot_interfaces)
install(TARGETS temperature_sensor DESTINATION lib/${PROJECT_NAME})

add_executable(temperature_monitor src/temperature_monitor.cpp)
ament_target_dependencies(temperature_monitor rclcpp my_robot_interfaces)
install(TARGETS temperature_monitor DESTINATION lib/${PROJECT_NAME})

add_executable(config_publisher src/config_publisher.cpp)
ament_target_dependencies(config_publisher rclcpp std_msgs)
install(TARGETS config_publisher DESTINATION lib/${PROJECT_NAME})

add_executable(big_publisher src/big_publisher.cpp)
ament_target_dependencies(big_publisher rclcpp std_msgs)
install(TARGETS big_publisher DESTINATION lib/${PROJECT_NAME})

add_executable(zero_copy_demo src/zero_copy_demo.cpp)
ament_target_dependencies(zero_copy_demo rclcpp std_msgs)
install(TARGETS zero_copy_demo DESTINATION lib/${PROJECT_NAME})

add_executable(lifecycle_demo src/lifecycle_demo.cpp)
ament_target_dependencies(lifecycle_demo rclcpp rclcpp_lifecycle my_robot_interfaces)
install(TARGETS lifecycle_demo DESTINATION lib/${PROJECT_NAME})

add_executable(crash_demo src/crash_demo.cpp)
ament_target_dependencies(crash_demo rclcpp std_msgs)
install(TARGETS crash_demo DESTINATION lib/${PROJECT_NAME})

add_executable(deadlock_demo src/deadlock_demo.cpp)
ament_target_dependencies(deadlock_demo rclcpp)
install(TARGETS deadlock_demo DESTINATION lib/${PROJECT_NAME})

add_executable(astar_planner src/astar_planner.cpp)
ament_target_dependencies(astar_planner rclcpp nav_msgs geometry_msgs)
target_include_directories(astar_planner PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
install(TARGETS astar_planner DESTINATION lib/${PROJECT_NAME})

add_executable(fake_map src/fake_map.cpp)
ament_target_dependencies(fake_map rclcpp nav_msgs)
install(TARGETS fake_map DESTINATION lib/${PROJECT_NAME})


add_executable(multi_demo src/multi_demo.cpp)
ament_target_dependencies(multi_demo rclcpp)

ament_target_dependencies(multi_demo rclcpp)

install(TARGETS multi_demo DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config urdf DESTINATION share/${PROJECT_NAME})

find_package(rclcpp_components REQUIRED)

add_library(temperature_sensor_component SHARED src/temperature_sensor_component.cpp)
ament_target_dependencies(temperature_sensor_component rclcpp rclcpp_components my_robot_interfaces)

add_library(temperature_monitor_component SHARED src/temperature_monitor_component.cpp)
ament_target_dependencies(temperature_monitor_component rclcpp rclcpp_components my_robot_interfaces)

rclcpp_components_register_node(temperature_sensor_component
  PLUGIN "my_robot_practice::TemperatureSensor"
  EXECUTABLE temperature_sensor_comp)

rclcpp_components_register_node(temperature_monitor_component
 PLUGIN "my_robot_practice::TemperatureMonitor"
 EXECUTABLE temperature_monitor_comp)

add_library(robot_tf_broadcaster_component SHARED src/robot_tf_broadcaster.cpp)
ament_target_dependencies(robot_tf_broadcaster_component rclcpp rclcpp_components geometry_msgs tf2 tf2_ros)

rclcpp_components_register_node(robot_tf_broadcaster_component
  PLUGIN "my_robot_practice::RobotTFBroadcaster"
  EXECUTABLE robot_tf_broadcaster)


install(TARGETS robot_tf_broadcaster_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

add_library(fake_robot_component SHARED src/fake_robot.cpp)
ament_target_dependencies(fake_robot_component rclcpp rclcpp_components geometry_msgs tf2 tf2_ros)

rclcpp_components_register_node(fake_robot_component
  PLUGIN "my_robot_practice::FakeRobot"
  EXECUTABLE fake_robot)

install(TARGETS fake_robot_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

add_library(wheel_odometry_component SHARED src/wheel_odometry.cpp)
ament_target_dependencies(wheel_odometry_component rclcpp rclcpp_components geometry_msgs nav_msgs tf2 tf2_ros)
target_include_directories(wheel_odometry_component PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)

rclcpp_components_register_node(wheel_odometry_component
  PLUGIN "my_robot_practice::WheelOdometry"
  EXECUTABLE wheel_odometry)

install(TARGETS wheel_odometry_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

add_library(fake_laser_component SHARED src/fake_laser.cpp)
ament_target_dependencies(fake_laser_component rclcpp rclcpp_components sensor_msgs geometry_msgs tf2 tf2_ros)

rclcpp_components_register_node(fake_laser_component
  PLUGIN "my_robot_practice::FakeLaser"
  EXECUTABLE fake_laser)

install(TARGETS fake_laser_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

add_library(scan_processor_component SHARED src/scan_processor.cpp)
ament_target_dependencies(scan_processor_component rclcpp rclcpp_components sensor_msgs)

rclcpp_components_register_node(scan_processor_component
  PLUGIN "my_robot_practice::ScanProcessor"
  EXECUTABLE scan_processor)

install(TARGETS scan_processor_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

add_library(urdf_inspector_component SHARED src/urdf_inspector.cpp)
ament_target_dependencies(urdf_inspector_component rclcpp rclcpp_components urdf)

rclcpp_components_register_node(urdf_inspector_component
  PLUGIN "my_robot_practice::URDFInspector"
  EXECUTABLE urdf_inspector)

install(TARGETS urdf_inspector_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

# ros2_control hardware plugin (loaded by controller_manager via pluginlib)
add_library(fake_diff_drive_hardware SHARED src/fake_diff_drive_hardware.cpp)
ament_target_dependencies(fake_diff_drive_hardware rclcpp rclcpp_lifecycle hardware_interface pluginlib)
pluginlib_export_plugin_description_file(hardware_interface fake_diff_drive_hardware.xml)

install(TARGETS fake_diff_drive_hardware
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

add_library(laser_position_listener_component SHARED src/laser_position_listener.cpp)
ament_target_dependencies(laser_position_listener_component rclcpp rclcpp_components geometry_msgs tf2_ros tf2_eigen Eigen3)

rclcpp_components_register_node(laser_position_listener_component
  PLUGIN "my_robot_practice::LaserPositionListener"
  EXECUTABLE laser_position_listener)

install(TARGETS laser_position_listener_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)


install(TARGETS temperature_sensor_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

install(TARGETS temperature_monitor_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)



if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  # unit tests for the diff-drive math (header-only, include/my_robot_practice/diff_drive_math.hpp)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_diff_drive_math test/test_diff_drive_math.cpp)
  target_include_directories(test_diff_drive_math PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)

  ament_add_gtest(test_astar test/test_astar.cpp)
  target_include_directories(test_astar PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
endif()

ament_package()
