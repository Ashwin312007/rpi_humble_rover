cmake_minimum_required(VERSION 3.8)
project(rpi_bot_bringup)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config worlds launch
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/nav_gui.py
    test/verify_nav2_sim.py
    test/verify_people_avoidance.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
