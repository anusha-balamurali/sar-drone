cmake_minimum_required(VERSION 3.8)
project(sar_drone)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# Install Python scripts
ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  scripts/drone_controller.py
  scripts/victim_detector.py
  scripts/mission_manager.py
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch, worlds, config, urdf
install(DIRECTORY
  launch worlds models urdf config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
