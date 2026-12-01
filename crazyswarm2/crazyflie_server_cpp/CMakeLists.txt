cmake_minimum_required(VERSION 3.8)
project(crazyflie_server_cpp)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(std_srvs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(crazyflie_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(motion_capture_tracking_interfaces REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(ros_environment REQUIRED)

if (DEFINED ENV{ROS_DISTRO})
  set(ROS_DISTRO_VALUE "$ENV{ROS_DISTRO}")
else()
  message(WARNING "ROS_DISTRO environment variable not set.")
  set(ROS_DISTRO_VALUE "unknown_distro")
endif()

add_subdirectory(deps/crazyflie_tools)

include_directories(
  deps/crazyflie_tools/crazyflie_cpp/include
  deps/crazyflie_tools/crazyflie_cpp/crazyflie-link-cpp/include
  ${EIGEN3_INCLUDE_DIRS}
)

add_executable(crazyflie_server
  src/crazyflie_server.cpp
)

if("${ROS_DISTRO_VALUE}" STREQUAL "humble")
  target_compile_definitions(crazyflie_server PRIVATE ROS_DISTRO_HUMBLE)
endif()

target_link_libraries(crazyflie_server
  crazyflie_cpp
  rclcpp::rclcpp
  tf2_ros::tf2_ros
  ${sensor_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${std_srvs_TARGETS}
  ${crazyflie_interfaces_TARGETS}
  ${motion_capture_tracking_interfaces_TARGETS}
)

install(TARGETS
  comCheck
  scan
  listParams
  listLogVariables
  listMemories
  reboot
  battery
  version
  console
  log
  setParam
  downloadUSDLogfile
  #
  crazyflie_server
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_test REQUIRED)
  add_executable(test_velocity_world_yaw test/test_velocity_world_yaw.cpp)
  ament_add_test(velocity_world_yaw
    COMMAND $<TARGET_FILE:test_velocity_world_yaw>
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
  add_executable(test_logging_reset test/test_logging_reset.cpp)
  ament_add_test(logging_reset
    COMMAND $<TARGET_FILE:test_logging_reset>
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
  add_executable(test_radio_traffic test/test_radio_traffic.cpp)
  target_include_directories(test_radio_traffic PRIVATE
    deps/crazyflie_tools/crazyflie_cpp/crazyflie-link-cpp/src)
  target_link_libraries(test_radio_traffic pthread)
  ament_add_test(radio_traffic
    COMMAND $<TARGET_FILE:test_radio_traffic>
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
  add_executable(test_mocap_routing test/test_mocap_routing.cpp)
  target_link_libraries(test_mocap_routing ${motion_capture_tracking_interfaces_TARGETS})
  ament_add_test(mocap_routing
    COMMAND $<TARGET_FILE:test_mocap_routing>
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
endif()

ament_package()
