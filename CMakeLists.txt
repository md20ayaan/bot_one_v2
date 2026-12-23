cmake_minimum_required(VERSION 3.16)
project(bot_one_v2)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY description worlds config launch docs firmware
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/safety_monitor_node.py
  scripts/safety_tuner_gui.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
