cmake_minimum_required(VERSION 3.8)
project(swift_pico_hw)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rc_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS highgui)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(arm_cpp src/arm.cpp)
ament_target_dependencies(arm_cpp rclcpp rc_msgs)

add_executable(cam_test src/cam_test.cpp)
target_link_libraries(cam_test
  cv_bridge::cv_bridge
  image_transport::image_transport
  opencv_highgui
  rclcpp::rclcpp
)

install(TARGETS arm_cpp cam_test RUNTIME DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS src/arm.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME}/)

ament_package()
