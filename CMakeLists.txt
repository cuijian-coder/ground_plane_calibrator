cmake_minimum_required(VERSION 3.0.2)
project(ground_plane_calibrator)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  sensor_msgs
  std_msgs
  geometry_msgs
  visualization_msgs
  pcl_conversions
  message_generation
)

find_package(PCL REQUIRED)
find_package(Eigen3 REQUIRED)

add_message_files(
  FILES
  PlaneCoefficients.msg
)

generate_messages(
  DEPENDENCIES
  std_msgs
)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS
    roscpp
    sensor_msgs
    std_msgs
    geometry_msgs
    visualization_msgs
    pcl_conversions
    message_runtime
  DEPENDS PCL
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

add_executable(ground_plane_calibrator_node
  src/ground_plane_calibrator_node.cpp
  src/ground_plane_calibrator.cpp
  src/hybrid_ground_segmenter.cpp
  src/hybird_preprocessor.cpp
)

add_dependencies(ground_plane_calibrator_node
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)

target_link_libraries(ground_plane_calibrator_node
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
)

install(TARGETS ground_plane_calibrator_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
