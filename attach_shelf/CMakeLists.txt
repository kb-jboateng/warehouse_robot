cmake_minimum_required(VERSION 3.8)
project(attach_shelf)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

add_library(attach_shelf_common STATIC
  src/robot_driver.cpp
  src/pre_approach_base.cpp
  src/cart_detector.cpp
)
target_include_directories(attach_shelf_common PUBLIC include)
ament_target_dependencies(attach_shelf_common rclcpp geometry_msgs sensor_msgs nav_msgs tf2)

add_executable(pre_approach_exe src/pre_approach.cpp)
target_link_libraries(pre_approach_exe attach_shelf_common)

add_executable(pre_approach_v2_exe src/pre_approach_v2.cpp)
target_link_libraries(pre_approach_v2_exe attach_shelf_common)

add_executable(approach_s_server_exe src/approach_service_server.cpp)
target_link_libraries(approach_s_server_exe attach_shelf_common)
ament_target_dependencies(approach_s_server_exe std_msgs tf2_ros tf2_geometry_msgs)

install(TARGETS
   pre_approach_exe
   pre_approach_v2_exe
   approach_s_server_exe
   DESTINATION lib/${PROJECT_NAME}
 )


# Install start files.
install(DIRECTORY
  launch
  rviz
  DESTINATION share/${PROJECT_NAME}/
)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/GoToLoading.srv"
)

rosidl_get_typesupport_target(cpp_typesupport_target
  ${PROJECT_NAME} rosidl_typesupport_cpp)
target_link_libraries(pre_approach_v2_exe "${cpp_typesupport_target}")
target_link_libraries(approach_s_server_exe "${cpp_typesupport_target}")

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

ament_package()
