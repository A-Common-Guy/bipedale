cmake_minimum_required(VERSION 3.16)
project(sandro_perception_cpp LANGUAGES CXX)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
  # The core repeats sandro_perception/height_profile.py's arithmetic step by
  # step. Fused multiply-adds (GCC's default on the Pi's aarch64) would round
  # a*b+c once where numpy rounds twice: a point on a cell's edge could fall
  # on the other side.
  add_compile_options(-ffp-contract=off)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(Eigen3 REQUIRED NO_MODULE)

# The estimator, without ROS: the tests and the replay tool link only this.
add_library(sandro_perception_core STATIC
  src/follower.cpp
  src/height_profile.cpp
  src/world_map.cpp
)
set_target_properties(sandro_perception_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(sandro_perception_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(sandro_perception_core PRIVATE Eigen3::Eigen)

# The node, loadable as a component (sandro_perception::HeightProfileNode).
add_library(sandro_perception_node SHARED src/height_profile_node.cpp)
target_include_directories(sandro_perception_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(sandro_perception_node sandro_perception_core)
ament_target_dependencies(sandro_perception_node
  diagnostic_msgs nav_msgs rclcpp rclcpp_components sensor_msgs std_msgs std_srvs tf2_msgs)
rclcpp_components_register_nodes(sandro_perception_node "sandro_perception::HeightProfileNode")

# And alone in its process, under the Python executable's name.
add_executable(height_profile src/main.cpp)
target_link_libraries(height_profile sandro_perception_node)
ament_target_dependencies(height_profile rclcpp)

# The core fed from a file: the parity test and the benchmark.
add_executable(replay src/replay.cpp)
target_link_libraries(replay sandro_perception_core)

# What the world map costs per scan, on the same simulated room as its test.
add_executable(world_bench tools/world_bench.cpp)
target_include_directories(world_bench PRIVATE test)
target_link_libraries(world_bench sandro_perception_core)

install(TARGETS sandro_perception_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(TARGETS height_profile replay world_bench DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(FILES README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_sandro_perception_core test/test_core.cpp)
  target_link_libraries(test_sandro_perception_core sandro_perception_core)
  # The world map on a simulated room (test/world_sim.hpp).
  ament_add_gtest(test_sandro_perception_world test/test_world.cpp)
  target_link_libraries(test_sandro_perception_world sandro_perception_core)

  # Both implementations on the same inputs (the traces come from
  # sandro_perception's rendered-depth harness, found beside this package).
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_parity test/test_parity.py
    ENV SANDRO_PERCEPTION_REPLAY=$<TARGET_FILE:replay>
    TIMEOUT 300)
endif()

ament_export_include_directories(include)
ament_package()
