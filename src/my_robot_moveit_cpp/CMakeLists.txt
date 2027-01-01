cmake_minimum_required(VERSION 3.8)
project(my_robot_moveit_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(rclcpp REQUIRED)

add_executable(arm_pose_test src/arm_pose_test.cpp)
target_include_directories(arm_pose_test PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_compile_features(arm_pose_test PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
ament_target_dependencies(
  arm_pose_test
  "moveit_ros_planning_interface"
  "rclcpp"
)

install(TARGETS arm_pose_test
  DESTINATION lib/${PROJECT_NAME})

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


find_package(moveit_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

add_executable(arm_tcp_pose_test src/arm_tcp_pose_test.cpp)

target_compile_features(arm_tcp_pose_test PRIVATE cxx_std_17)

ament_target_dependencies(
  arm_tcp_pose_test
  rclcpp
  moveit_ros_planning_interface
  moveit_msgs
)

target_link_libraries(arm_tcp_pose_test Eigen3::Eigen)


install(
  TARGETS arm_tcp_pose_test
  DESTINATION lib/my_robot_moveit_cpp
)

find_package(geometry_msgs REQUIRED)

add_executable(
  arm_cartesian_test
  src/arm_cartesian_test.cpp
)

target_compile_features(
  arm_cartesian_test
  PUBLIC cxx_std_17
)

ament_target_dependencies(
  arm_cartesian_test
  rclcpp
  geometry_msgs
  moveit_ros_planning_interface
  moveit_msgs
)

target_link_libraries(
  arm_cartesian_test
  Eigen3::Eigen
)

install(
  TARGETS arm_cartesian_test
  DESTINATION lib/${PROJECT_NAME}
)

add_executable(arm_lift_test src/arm_lift_test.cpp)

target_compile_features(
  arm_lift_test PUBLIC cxx_std_17
)

ament_target_dependencies(
  arm_lift_test
  rclcpp
  geometry_msgs
  moveit_ros_planning_interface
  moveit_msgs
)

target_link_libraries(
  arm_lift_test
  Eigen3::Eigen
)

install(
  TARGETS arm_lift_test
  DESTINATION lib/${PROJECT_NAME}
)

add_executable(
  arm_transfer_test
  src/arm_transfer_test.cpp
)

target_compile_features(
  arm_transfer_test PUBLIC cxx_std_17
)

ament_target_dependencies(
  arm_transfer_test
  rclcpp
  geometry_msgs
  moveit_ros_planning_interface
  moveit_msgs
)

target_link_libraries(
  arm_transfer_test
  Eigen3::Eigen
)

install(
  TARGETS arm_transfer_test
  DESTINATION lib/${PROJECT_NAME}
)

add_executable(arm_place_test src/arm_place_test.cpp)

target_compile_features(
  arm_place_test PUBLIC cxx_std_17
)

ament_target_dependencies(
  arm_place_test
  rclcpp
  geometry_msgs
  moveit_ros_planning_interface
  moveit_msgs
)

target_link_libraries(
  arm_place_test
  Eigen3::Eigen
)

install(
  TARGETS arm_place_test
  DESTINATION lib/${PROJECT_NAME}
)

add_executable(arm_retreat_test src/arm_retreat_test.cpp)

target_compile_features(arm_retreat_test PUBLIC cxx_std_17)

ament_target_dependencies(arm_retreat_test
  rclcpp
  geometry_msgs
  moveit_ros_planning_interface
  moveit_msgs
)

target_link_libraries(arm_retreat_test Eigen3::Eigen)

install(TARGETS arm_retreat_test
  DESTINATION lib/${PROJECT_NAME}
)

foreach(target
  arm_repick_descent_test
  arm_repick_lift_test
)
  add_executable(${target} src/${target}.cpp)

  target_compile_features(${target} PUBLIC cxx_std_17)

  ament_target_dependencies(${target}
    rclcpp
    geometry_msgs
    moveit_ros_planning_interface
    moveit_msgs
  )

  target_link_libraries(${target} Eigen3::Eigen)

  install(TARGETS ${target}
    DESTINATION lib/${PROJECT_NAME}
  )
endforeach()

ament_package()
