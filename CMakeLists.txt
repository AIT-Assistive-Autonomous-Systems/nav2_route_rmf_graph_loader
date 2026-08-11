cmake_minimum_required(VERSION 3.13)
project(nav2_route_rmf)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav2_route REQUIRED)
find_package(nav2_util REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)

set(dependencies
  nav2_core
  nav2_costmap_2d
  nav2_msgs
  nav2_util
  pluginlib
  rclcpp
  tf2_ros
  yaml_cpp_vendor
)

add_library(${PROJECT_NAME} SHARED
  src/nav_graph_file_loader.cpp
  src/dynamic_lanes_scorer.cpp
)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
  # nav2_route's headers, deliberately without its libraries: linking them stops
  # route_server loading the stock scorers, see test/test_plugin_load_order.cpp.
  ${nav2_route_INCLUDE_DIRS}
)

ament_target_dependencies(${PROJECT_NAME} ${dependencies})

# ... and this turns an accidental use of a nav2_route symbol into a link error
# rather than a runtime one.
target_link_options(${PROJECT_NAME} PRIVATE -Wl,--no-undefined)

target_link_libraries(${PROJECT_NAME}
  yaml-cpp::yaml-cpp
)

pluginlib_export_plugin_description_file(nav2_route plugins.xml)

install(DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_ros REQUIRED)
  find_package(ament_index_cpp REQUIRED)

  install(DIRECTORY test/test_graphs
    DESTINATION share/${PROJECT_NAME}
  )

  ament_add_ros_isolated_gtest(
    test_nav_graph_file_loader test/test_nav_graph_file_loader.cpp)
  target_link_libraries(test_nav_graph_file_loader ${PROJECT_NAME})
  ament_target_dependencies(test_nav_graph_file_loader ${dependencies} ament_index_cpp)

  ament_add_ros_isolated_gtest(
    test_dynamic_lanes_scorer test/test_dynamic_lanes_scorer.cpp)
  target_link_libraries(test_dynamic_lanes_scorer ${PROJECT_NAME})
  ament_target_dependencies(test_dynamic_lanes_scorer ${dependencies} nav2_route)

  # Its own executable, and deliberately not linked against this library: it
  # reaches the plugins through pluginlib alone, exactly as route_server does.
  # Either linking them or sharing a process with the suites above would load
  # nav2_route's edge_scorers first and hide the fault.
  ament_add_ros_isolated_gtest(
    test_plugin_load_order test/test_plugin_load_order.cpp)
  target_include_directories(test_plugin_load_order PRIVATE ${nav2_route_INCLUDE_DIRS})
  ament_target_dependencies(test_plugin_load_order ${dependencies} nav2_route)
endif()

ament_export_include_directories(include/${PROJECT_NAME})
ament_export_libraries(${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
# nav2_route belongs here even though it is kept out of this library's own link
# line: our public headers include its interfaces, so anything that includes
# them needs to find it. The load-order fault is about what *this* library
# carries into route_server's process, not about what consumers link.
ament_export_dependencies(${dependencies} nav2_route)
ament_package()
