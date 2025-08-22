cmake_minimum_required(VERSION 3.8)
project(mirte_location_markers)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# Interface deps used inside your .srv files
find_package(geometry_msgs REQUIRED)

# Generate the Python (and C++) artifacts for the service
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/MoveTo.srv"
  "srv/GetStoredPose.srv"
  "srv/StorePose.srv"
  "srv/MoveForward.srv"
  "srv/RotateCCW.srv"
  DEPENDENCIES geometry_msgs
)

# Python node scripts (must be executable: chmod +x)
install(PROGRAMS
  scripts/move_to_server.py
  scripts/marker_publisher.py
  scripts/pose_manager.py
  scripts/simple_navigation_script.py
  DESTINATION lib/${PROJECT_NAME}
)

# Make downstream packages can find the generated Python service at runtime
ament_export_dependencies(rosidl_default_runtime)

# Install non-code resources (e.g., maps) into share/<pkg>
install(DIRECTORY locations/
  DESTINATION share/${PROJECT_NAME}/locations
)

ament_package()
