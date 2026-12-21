cmake_minimum_required(VERSION 3.8)
project(amr_bringup)

find_package(ament_cmake REQUIRED)

# Install all launch descriptions into the ament package index.
# No existing robot packages are modified.
install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/amr_session_supervisor.py
  scripts/amr_auto_start.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
