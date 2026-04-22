cmake_minimum_required(VERSION 3.0.2)
project(activity_control_pkg)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  geometry_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  angles
)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES route_target_publisher
  CATKIN_DEPENDS roscpp std_msgs geometry_msgs tf2 tf2_ros tf2_geometry_msgs angles
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

add_library(route_target_publisher
  src/route_target_publisher.cpp
)
target_link_libraries(route_target_publisher
  ${catkin_LIBRARIES}
)

add_executable(route_target_publisher_node
  src/route_target_publisher_main.cpp
)
target_link_libraries(route_target_publisher_node
  route_target_publisher
  ${catkin_LIBRARIES}
)

add_executable(route_test_node
  src/route_test_node.cpp
)
target_link_libraries(route_test_node
  route_target_publisher
  ${catkin_LIBRARIES}
)

install(TARGETS
  route_target_publisher
  route_target_publisher_node
  route_test_node
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)

install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
  FILES_MATCHING PATTERN "*.launch"
)
