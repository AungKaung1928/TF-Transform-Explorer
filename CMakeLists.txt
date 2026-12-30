cmake_minimum_required(VERSION 3.8)
project(tf_explorer)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)

# ==============================================================================
# DEPENDENCIES
# ==============================================================================
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(pluginlib REQUIRED)

# For custom message generation
find_package(rosidl_default_generators REQUIRED)

# ==============================================================================
# CUSTOM MESSAGE GENERATION
# ==============================================================================
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/TFDiagnostics.msg"
  DEPENDENCIES std_msgs
)

# ==============================================================================
# STANDALONE NODES
# ==============================================================================
set(NODE_DEPS
  rclcpp
  tf2
  tf2_ros
  tf2_msgs
  tf2_geometry_msgs
  geometry_msgs
  nav_msgs
  sensor_msgs
  visualization_msgs
  std_msgs
)

# TF Monitor Node
add_executable(tf_monitor_node src/tf_monitor_node.cpp)
target_include_directories(tf_monitor_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(tf_monitor_node ${NODE_DEPS})

# Frame Broadcaster Node
add_executable(frame_broadcaster_node src/frame_broadcaster_node.cpp)
target_include_directories(frame_broadcaster_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(frame_broadcaster_node ${NODE_DEPS})

# TF Anomaly Detector Node
add_executable(tf_anomaly_detector src/tf_anomaly_detector.cpp)
target_include_directories(tf_anomaly_detector PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(tf_anomaly_detector ${NODE_DEPS})
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(tf_anomaly_detector "${cpp_typesupport_target}")

# Simple Wiggle Recovery Node
add_executable(simple_wiggle_recovery src/simple_wiggle_recovery.cpp)
target_include_directories(simple_wiggle_recovery PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(simple_wiggle_recovery rclcpp geometry_msgs)

# Patrol Node (autonomous navigation)
add_executable(patrol_node src/patrol_node.cpp)
target_include_directories(patrol_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(patrol_node rclcpp rclcpp_action nav2_msgs geometry_msgs)

# ==============================================================================
# COSTMAP LAYER PLUGIN
# ==============================================================================
add_library(keepout_layer SHARED src/keepout_layer.cpp)
target_include_directories(keepout_layer PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(keepout_layer
  rclcpp
  nav2_costmap_2d
  pluginlib
)

# ==============================================================================
# INSTALL
# ==============================================================================
install(TARGETS
  tf_monitor_node
  frame_broadcaster_node
  tf_anomaly_detector
  simple_wiggle_recovery
  patrol_node
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS
  keepout_layer
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY
  include/
  DESTINATION include
)

install(DIRECTORY
  launch
  config
  rviz
  worlds
  description
  DESTINATION share/${PROJECT_NAME}
)

install(FILES
  costmap_plugins.xml
  DESTINATION share/${PROJECT_NAME}
)

# ==============================================================================
# PLUGIN EXPORT
# ==============================================================================
pluginlib_export_plugin_description_file(nav2_costmap_2d costmap_plugins.xml)

ament_export_include_directories(include)
ament_export_libraries(keepout_layer)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(nav2_util REQUIRED)
  find_package(rosgraph_msgs REQUIRED)
  ament_add_gtest(test_keepout_layer test/test_keepout_layer.cpp)
  target_link_libraries(test_keepout_layer keepout_layer)
  ament_target_dependencies(test_keepout_layer rclcpp nav2_costmap_2d nav2_util)

  # The node source is compiled into the test without its main(): gtest brings its own.
  ament_add_gtest(test_tf_monitor_node test/test_tf_monitor_node.cpp src/tf_monitor_node.cpp TIMEOUT 60)
  target_compile_definitions(test_tf_monitor_node PRIVATE TF_EXPLORER_NO_MAIN)
  target_include_directories(test_tf_monitor_node PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  ament_target_dependencies(test_tf_monitor_node ${NODE_DEPS})

  ament_add_gtest(test_tf_anomaly_detector
    test/test_tf_anomaly_detector.cpp src/tf_anomaly_detector.cpp TIMEOUT 120)
  target_compile_definitions(test_tf_anomaly_detector PRIVATE TF_EXPLORER_NO_MAIN)
  target_include_directories(test_tf_anomaly_detector PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  ament_target_dependencies(test_tf_anomaly_detector ${NODE_DEPS} rosgraph_msgs)
  target_link_libraries(test_tf_anomaly_detector "${cpp_typesupport_target}")

  ament_add_gtest(test_tf_lab_missing_link
    test/test_tf_lab_missing_link.cpp src/tf_anomaly_detector.cpp TIMEOUT 60)
  target_compile_definitions(test_tf_lab_missing_link PRIVATE TF_EXPLORER_NO_MAIN)
  target_include_directories(test_tf_lab_missing_link PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  ament_target_dependencies(test_tf_lab_missing_link ${NODE_DEPS})
  target_link_libraries(test_tf_lab_missing_link "${cpp_typesupport_target}")

  ament_add_gtest(test_simple_wiggle_recovery
    test/test_simple_wiggle_recovery.cpp src/simple_wiggle_recovery.cpp TIMEOUT 60)
  target_compile_definitions(test_simple_wiggle_recovery PRIVATE TF_EXPLORER_NO_MAIN)
  target_include_directories(test_simple_wiggle_recovery PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  ament_target_dependencies(test_simple_wiggle_recovery rclcpp geometry_msgs)

  ament_add_gtest(test_frame_broadcaster_node
    test/test_frame_broadcaster_node.cpp src/frame_broadcaster_node.cpp TIMEOUT 60)
  target_compile_definitions(test_frame_broadcaster_node PRIVATE TF_EXPLORER_NO_MAIN)
  target_include_directories(test_frame_broadcaster_node PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  ament_target_dependencies(test_frame_broadcaster_node ${NODE_DEPS})

  ament_add_gtest(test_patrol_node test/test_patrol_node.cpp TIMEOUT 120)
  target_include_directories(test_patrol_node PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  ament_target_dependencies(test_patrol_node rclcpp rclcpp_action nav2_msgs geometry_msgs)

  # Starts the four launch-file nodes and checks each exits with code 0 on SIGINT.
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_clean_exit.launch.py TIMEOUT 60)
endif()

ament_package()