cmake_minimum_required(VERSION 3.0.2)
project(auto_explore)

find_package(catkin REQUIRED COMPONENTS
  message_generation
  actionlib_msgs
  geometry_msgs
)

catkin_python_setup()

add_action_files(DIRECTORY action FILES Explore.action)
generate_messages(DEPENDENCIES actionlib_msgs geometry_msgs)

catkin_package(CATKIN_DEPENDS message_runtime actionlib_msgs geometry_msgs)

catkin_install_python(PROGRAMS
  scripts/explore_server.py
  scripts/start_explore.py
  scripts/coverage_logger.py
  scripts/check_setup.py
  scripts/adaptive_nav_tuner.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch config rviz
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

if(CATKIN_ENABLE_TESTING)
  find_package(rostest QUIET)
  catkin_add_nosetests(test)
endif()
