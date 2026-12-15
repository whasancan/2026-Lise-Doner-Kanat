cmake_minimum_required(VERSION 3.8)
project(lise_sim)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config models worlds
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/randomize_targets.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
