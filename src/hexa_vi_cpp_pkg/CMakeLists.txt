cmake_minimum_required(VERSION 3.8)
project(hexa_vi_cpp_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(hexa_vi_interfaces REQUIRED)
find_package(Curses REQUIRED)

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
add_executable(can_read src/can_read.cpp)
ament_target_dependencies(can_read rclcpp hexa_vi_interfaces)

add_executable(SMC_motor src/SMC_motor.cpp)
ament_target_dependencies(SMC_motor rclcpp hexa_vi_interfaces)

add_executable(control src/control.cpp)
ament_target_dependencies(control rclcpp hexa_vi_interfaces)

add_executable(data_gather src/data_gather.cpp)
ament_target_dependencies(data_gather rclcpp hexa_vi_interfaces)

install(TARGETS
  can_read
  SMC_motor
  control
  data_gather
  DESTINATION lib/${PROJECT_NAME}
)
ament_package()
