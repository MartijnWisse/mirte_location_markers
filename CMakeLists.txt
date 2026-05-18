cmake_minimum_required(VERSION 3.8)
project(mirte_location_markers)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# Interface deps used inside your .srv files
find_package(geometry_msgs REQUIRED)

# Python node scripts (must be executable: chmod +x)
install(PROGRAMS
  scripts/move_to_server.py
  scripts/marker_publisher.py
  scripts/pose_manager.py
  scripts/simple_navigation_script.py
  DESTINATION lib/${PROJECT_NAME}
)

# Install non-code resources (e.g., maps) into share/<pkg>
install(DIRECTORY locations/
  DESTINATION share/${PROJECT_NAME}/locations
)

ament_package()
