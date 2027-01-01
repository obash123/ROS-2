cmake_minimum_required(VERSION 3.20)
project(rosmaster_obstacle_course NONE)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config maps
  DESTINATION share/${PROJECT_NAME})

install(FILES obstacle_course.world
  DESTINATION share/${PROJECT_NAME}/worlds)

install(PROGRAMS
  scripts/generate_map.py
  scripts/go_to_goal.py
  scripts/run_course.py
  scripts/wait_for_robot.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
