cmake_minimum_required(VERSION 3.8)
project(lab3_robot_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
find_package(std_msgs REQUIRED)
find_package(behaviortree_cpp REQUIRED)

include_directories(include)

add_executable(hotel_smacc2_node src/hotel_smacc2_node.cpp)
ament_target_dependencies(hotel_smacc2_node rclcpp)

add_executable(hotel_bt_node src/hotel_bt_node.cpp)
ament_target_dependencies(hotel_bt_node rclcpp behaviortree_cpp)

install(TARGETS
  hotel_smacc2_node
  hotel_bt_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  lab3_robot_control/p_controller_sim.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  config
  urdf
  launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()