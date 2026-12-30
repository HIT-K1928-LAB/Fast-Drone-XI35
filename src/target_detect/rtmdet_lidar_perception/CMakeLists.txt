cmake_minimum_required(VERSION 3.0.2)
project(rtmdet_lidar_perception)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_BUILD_TYPE "Release")

find_package(catkin REQUIRED COMPONENTS
  roscpp
  geometry_msgs
  nav_msgs
  sensor_msgs
  std_msgs
  tf2
  visualization_msgs
  image_transport
  message_filters
  message_generation
  cv_bridge_454
)

if(EXISTS "/usr/local/include/tensorrt")
  message(STATUS "tensorrt include directory: /usr/local/include/tensorrt")
  link_directories(/usr/local/tensorrt/lib)
  include_directories(/usr/local/include/tensorrt)
else()
  message(STATUS "external path for tensorrt not found")
endif()

set(OpenCV_DIR /usr/local/opencv-4.5.4/lib/cmake/opencv4)
find_package(OpenCV REQUIRED)
find_package(CUDA REQUIRED)

add_message_files(FILES Detection2D.msg Detection2DArray.msg)
generate_messages(DEPENDENCIES std_msgs)

catkin_package(
  CATKIN_DEPENDS roscpp geometry_msgs nav_msgs sensor_msgs std_msgs tf2 visualization_msgs image_transport message_filters message_runtime cv_bridge_454
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${CUDA_INCLUDE_DIRS}
  /usr/include/aarch64-linux-gnu
)

link_directories(
  /usr/lib/aarch64-linux-gnu
)

add_library(rtmdet_lidar_target_tracker
  src/lidar_target_tracker.cpp
)

target_link_libraries(rtmdet_lidar_target_tracker
  ${OpenCV_LIBRARIES}
)

add_executable(rtmdet_lidar_fusion
  src/rtmdet_lidar_fusion.cpp
)

target_link_libraries(rtmdet_lidar_fusion
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
  ${CUDA_LIBRARIES}
  nvinfer
  rtmdet_lidar_target_tracker
)
add_dependencies(rtmdet_lidar_fusion ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
catkin_install_python(PROGRAMS scripts/rtmdet_detection_frontend.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
