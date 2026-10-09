cmake_minimum_required(VERSION 3.8)
project(lab02)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(urdf REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/SolveIK.srv"
  DEPENDENCIES geometry_msgs sensor_msgs
)

# Shared KDL helper (URDF -> KDL tree, FK, Jacobian, joint limits), used by test_jacobians and test_ik
add_library(kdl_helper STATIC src/kdl_helper.cpp)
target_include_directories(kdl_helper PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  ${EIGEN3_INCLUDE_DIR})
ament_target_dependencies(kdl_helper kdl_parser urdf)

add_executable(test_jacobians src/test_jacobians.cpp)
target_link_libraries(test_jacobians kdl_helper)
ament_target_dependencies(test_jacobians rclcpp)

# Part 4 (test_ik): uncomment once src/test_ik.cpp exists
add_executable(test_ik src/test_ik.cpp)
target_link_libraries(test_ik kdl_helper)
ament_target_dependencies(test_ik rclcpp sensor_msgs geometry_msgs visualization_msgs)

# Ensure test_ik can include the generated service header
rosidl_get_typesupport_target(cpp_typesupport_target
  ${PROJECT_NAME} "rosidl_typesupport_cpp"
)
target_link_libraries(test_ik "${cpp_typesupport_target}")

install(TARGETS
  test_jacobians
  test_ik
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_export_dependencies(rosidl_default_runtime)

ament_package()