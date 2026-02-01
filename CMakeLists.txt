cmake_minimum_required(VERSION 3.8)
project(drone_vision)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclpy REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

# Generate messages
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/PersonTracking.msg"
  DEPENDENCIES std_msgs geometry_msgs
)

# Install Python executables (without .py extension for ros2 run)
install(PROGRAMS
  drone_vision/camera_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME camera_node
)

install(PROGRAMS
  drone_vision/mavlink_listener.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME mavlink_listener
)

install(PROGRAMS
  drone_vision/drone_control.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME drone_control
)

# Install Python package
install(DIRECTORY drone_vision/
  DESTINATION lib/python3.10/site-packages/${PROJECT_NAME}
  FILES_MATCHING PATTERN "*.py"
  PATTERN "__pycache__" EXCLUDE
)

# Install launch files
install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}/
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
