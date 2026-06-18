cmake_minimum_required(VERSION 3.8)
project(robot_odometry)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(sensor_msgs REQUIRED)

# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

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
endif()

# Include Eigen3 directories
include_directories(${EIGEN3_INCLUDE_DIRS})

# Create executable FIRST
add_executable(${PROJECT_NAME}_node src/${PROJECT_NAME}_node.cpp)

# Then link ROS2 dependencies
ament_target_dependencies(${PROJECT_NAME}_node
    sensor_msgs
    rclcpp
    nav_msgs
    geometry_msgs
    tf2
    tf2_ros)

# Then link Eigen3
target_link_libraries(${PROJECT_NAME}_node
    ${EIGEN3_LIBRARIES})

# Install targets
install(TARGETS
        ${PROJECT_NAME}_node
        DESTINATION lib/${PROJECT_NAME})



ament_package()
