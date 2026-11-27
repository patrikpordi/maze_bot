cmake_minimum_required(VERSION 3.8)
project(maze_bot_cpp)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)

# ---------------------------------------------------------------- nodes
# The algorithms live in header-only files under include/ (no ROS in them),
# so the same code is used by the nodes and by the unit tests.

add_executable(wall_follower src/wall_follower.cpp)
target_include_directories(wall_follower PRIVATE include)
target_link_libraries(wall_follower
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS} ${sensor_msgs_TARGETS} ${std_msgs_TARGETS})

add_executable(aruco_tf src/aruco_tf.cpp)
target_include_directories(aruco_tf PRIVATE include)
target_link_libraries(aruco_tf
  rclcpp::rclcpp tf2::tf2 tf2_ros::tf2_ros cv_bridge::cv_bridge
  ${geometry_msgs_TARGETS} ${sensor_msgs_TARGETS} ${visualization_msgs_TARGETS}
  ${OpenCV_LIBS} Eigen3::Eigen)

add_executable(tf_matrix src/tf_matrix.cpp)
target_include_directories(tf_matrix PRIVATE include)
target_link_libraries(tf_matrix
  rclcpp::rclcpp tf2::tf2 tf2_ros::tf2_ros
  ${geometry_msgs_TARGETS} Eigen3::Eigen)

install(TARGETS wall_follower aruco_tf tf_matrix
  DESTINATION lib/${PROJECT_NAME})

# ---------------------------------------------------------------- tests
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_wall_follower_logic test/test_wall_follower_logic.cpp)
  target_include_directories(test_wall_follower_logic PRIVATE include)

  ament_add_gtest(test_matrix test/test_matrix.cpp)
  target_include_directories(test_matrix PRIVATE include)
  target_link_libraries(test_matrix ${geometry_msgs_TARGETS} Eigen3::Eigen)
endif()

ament_package()
