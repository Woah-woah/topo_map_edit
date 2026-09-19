cmake_minimum_required(VERSION 3.8)
project(topology_map_editor)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rviz_common REQUIRED)
find_package(rviz_rendering REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)

set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTOUIC ON)
set(CMAKE_INCLUDE_CURRENT_DIR ON)

include_directories(include)

add_library(${PROJECT_NAME} SHARED
  src/topology_editor_tool.cpp
  src/topology_editor_panel.cpp
  src/terrain_editor_tool.cpp
  src/terrain_editor_panel.cpp
  src/terrain_map.cpp
  include/topology_map_editor/topology_types.hpp
  include/topology_map_editor/topology_editor_tool.hpp
  include/topology_map_editor/topology_editor_panel.hpp
  include/topology_map_editor/terrain_editor_tool.hpp
  include/topology_map_editor/terrain_editor_panel.hpp
)

target_link_libraries(${PROJECT_NAME}
  Qt5::Widgets
  yaml-cpp
)

ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  rviz_common
  rviz_rendering
  geometry_msgs
  nav_msgs
  visualization_msgs
  pluginlib
)

pluginlib_export_plugin_description_file(rviz_common plugin_description.xml)

install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include/
)

install(FILES plugin_description.xml LICENSE README.md
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY launch rviz resource
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  enable_testing()
  add_executable(terrain_map_test test/terrain_map_test.cpp)
  target_link_libraries(terrain_map_test ${PROJECT_NAME})
  ament_target_dependencies(terrain_map_test nav_msgs)
  add_test(NAME terrain_map_test COMMAND terrain_map_test)
  add_executable(terrain_plugin_test test/terrain_plugin_test.cpp)
  target_link_libraries(terrain_plugin_test ${PROJECT_NAME})
  ament_target_dependencies(terrain_plugin_test rclcpp rviz_common pluginlib nav_msgs visualization_msgs)
  add_test(NAME terrain_plugin_test COMMAND terrain_plugin_test)
  set_tests_properties(terrain_plugin_test PROPERTIES ENVIRONMENT "QT_QPA_PLATFORM=offscreen" TIMEOUT 30)
endif()

ament_package()
