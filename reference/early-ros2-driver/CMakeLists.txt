cmake_minimum_required(VERSION 3.5)
project(cpp_pkg)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()


# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(Curses REQUIRED)
include_directories(${CURSES_INCLUDE_DIR})

include_directories(include/cpp_pkg)
add_library(motor_node src/MotorDriver.cpp src/CANInterface.cpp)



#add_executable(test_node src/test.cpp)
#ament_target_dependencies(test_node rclcpp std_msgs)
add_executable(Main_node src/hexa.cpp)
target_link_libraries(Main_node ${CURSES_LIBRARIES})
ament_target_dependencies(Main_node rclcpp std_msgs)
target_link_libraries(Main_node motor_node)
#add_executable(Motor_node src/MotorDriver.cpp)
#ament_target_dependencies(Motor_node rclcpp std_msgs)
#add_executable(Can_node src/CANInterface.cpp)
#ament_target_dependencies(Can_node rclcpp std_msgs)


install(TARGETS

Main_node

DESTINATION lib/${PROJECT_NAME})


ament_package()
