cmake_minimum_required(VERSION 3.14)
project(autoware_lidar_pose_initializer)

# Before the messages: their FindTinyXML2 sets other names than pluginlib of Humble needs
find_package(pluginlib REQUIRED)
find_package(autoware_cmake REQUIRED)
autoware_package()

# Only for the RViz panel. ament_auto would give them to the node too.
set(RVIZ_PLUGIN_DEPENDENCIES pluginlib rviz_common)
list(REMOVE_ITEM ${PROJECT_NAME}_FOUND_BUILD_DEPENDS ${RVIZ_PLUGIN_DEPENDENCIES})

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/coarse_search.cpp
  src/lane_points.cpp
  src/lidar_pose_initializer_node.cpp
  src/map_index.cpp
  src/scan.cpp
  src/search_map.cpp
  src/selection.cpp
  src/stop_check.cpp
)

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "autoware::lidar_pose_initializer::LidarPoseInitializer"
  EXECUTABLE ${PROJECT_NAME}_node
  EXECUTOR SingleThreadedExecutor
)

# Panel for RViz
find_package(Qt5 REQUIRED COMPONENTS Widgets)
ament_auto_add_library(${PROJECT_NAME}_rviz_plugin SHARED
  src/rviz_plugin/lidar_pose_initializer_panel.cpp
  src/rviz_plugin/lidar_pose_initializer_panel.hpp
)
ament_target_dependencies(${PROJECT_NAME}_rviz_plugin SYSTEM ${RVIZ_PLUGIN_DEPENDENCIES})
set_target_properties(${PROJECT_NAME}_rviz_plugin PROPERTIES AUTOMOC ON)
target_compile_definitions(${PROJECT_NAME}_rviz_plugin PRIVATE QT_NO_KEYWORDS)
target_link_libraries(${PROJECT_NAME}_rviz_plugin Qt5::Widgets)
pluginlib_export_plugin_description_file(rviz_common plugins/plugin_description.xml)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  ament_auto_add_gtest(test_${PROJECT_NAME}
    test/test_lane_points.cpp
    test/test_scan.cpp
    test/test_search_map.cpp
    test/test_selection.cpp
    test/test_stop_check.cpp
  )
  target_include_directories(test_${PROJECT_NAME} PRIVATE src)
endif()

autoware_ament_auto_package(
  INSTALL_TO_SHARE
  config
  launch
  plugins
)
