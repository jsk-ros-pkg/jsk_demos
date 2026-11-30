cmake_minimum_required(VERSION 3.0.2)
project(oe_skin_demos)

find_package(catkin REQUIRED)

catkin_package()

file(GLOB SCRIPT_PROGRAMS scripts/*.py)
catkin_install_python(PROGRAMS ${SCRIPT_PROGRAMS}
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/scripts
)
install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
)
