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
find_package(controller_msg REQUIRED)      # PID tuning msg
find_package(error_msg REQUIRED)           # Error visualization msg
find_package(whycode_interfaces REQUIRED)  # WhyCode interfaces
find_package(std_msgs REQUIRED)            # Header, for /controller_heartbeat
find_package(Eigen3 REQUIRED)              # Linear algebra, for the LQR controller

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

# --- C++ PID controller: pico_controller_PID_cpp ------------------------------
add_executable(pico_controller_PID_cpp src/pico_controller_PID.cpp)
ament_target_dependencies(pico_controller_PID_cpp
  rclcpp
  rc_msgs
  controller_msg
  error_msg
  whycode_interfaces
  std_msgs
)

install(
  TARGETS pico_controller_PID_cpp
  DESTINATION lib/${PROJECT_NAME}
)

# --- C++ LQR controller: pico_controller_LQR_cpp ------------------------------
# The LQR boilerplate (src/pico_controller_LQR.cpp) does not compile until you
# fill in the blanks (A, B, Q, R, K and u). Fill the boilerplate first, then
# uncomment the lines below and run colcon build.
# add_executable(pico_controller_LQR_cpp src/pico_controller_LQR.cpp)
# ament_target_dependencies(pico_controller_LQR_cpp
#   rclcpp
#   rc_msgs
#   error_msg
#   whycode_interfaces
#   std_msgs
# )
# target_link_libraries(pico_controller_LQR_cpp Eigen3::Eigen)
# install(
#   TARGETS pico_controller_LQR_cpp
#   DESTINATION lib/${PROJECT_NAME}
# )

# --- Python controllers: pico_controller_PID.py, pico_controller_LQR.py -------
install(
  PROGRAMS src/pico_controller_PID.py src/pico_controller_LQR.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
