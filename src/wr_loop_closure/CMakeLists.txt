cmake_minimum_required(VERSION 3.8)
project(wr_loop_closure)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Ceres REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters io registration)
find_package(pcl_conversions REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(visualization_msgs REQUIRED)

add_library(loop_closure_core
  src/pose_graph.cpp
  src/scan_context.cpp)
target_compile_features(loop_closure_core PUBLIC cxx_std_17)
target_include_directories(loop_closure_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${PCL_INCLUDE_DIRS})
target_link_libraries(loop_closure_core
  Ceres::ceres
  Eigen3::Eigen
  ${PCL_LIBRARIES})

add_executable(loop_closure_node src/loop_closure_node.cpp)
target_compile_features(loop_closure_node PUBLIC cxx_std_17)
target_include_directories(loop_closure_node PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(loop_closure_node loop_closure_core ${PCL_LIBRARIES})
ament_target_dependencies(loop_closure_node
  nav_msgs pcl_conversions rclcpp sensor_msgs std_msgs std_srvs visualization_msgs)

install(TARGETS loop_closure_core loop_closure_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_scan_context test/test_scan_context.cpp)
  target_link_libraries(test_scan_context loop_closure_core)
  ament_add_gtest(test_pose_graph test/test_pose_graph.cpp)
  target_link_libraries(test_pose_graph loop_closure_core)
endif()

ament_export_include_directories(include)
ament_export_libraries(loop_closure_core)
ament_package()
