cmake_minimum_required(VERSION 3.8)
project(ual_px4_control)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(px4_web_control)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)
install(PROGRAMS
  scripts/px4_control.sh scripts/px4_flight.sh scripts/px4_web.sh
  DESTINATION lib/${PROJECT_NAME})
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/scripts/px4_sim.sh")
  install(PROGRAMS scripts/px4_sim.sh DESTINATION lib/${PROJECT_NAME})
endif()
install(DIRECTORY px4_web_control/static
  DESTINATION "${PYTHON_INSTALL_DIR}/px4_web_control")

ament_package()
