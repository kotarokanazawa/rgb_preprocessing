cmake_minimum_required(VERSION 3.0.2)
project(rgb_preprocessing)

add_compile_options(-std=c++14)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  sensor_msgs
  image_transport
  cv_bridge
)
find_package(PkgConfig REQUIRED)
find_package(OpenCV REQUIRED)

find_path(APRILTAG_INCLUDE_DIR
  NAMES apriltag/apriltag.h
  PATHS /usr/local/include
  NO_DEFAULT_PATH
)

find_library(APRILTAG_LIBRARY
  NAMES apriltag
  PATHS /usr/local/lib /usr/local/lib/x86_64-linux-gnu
  NO_DEFAULT_PATH
)

if(NOT APRILTAG_INCLUDE_DIR OR NOT APRILTAG_LIBRARY)
  message(FATAL_ERROR "AprilTag v3 not found in /usr/local (need apriltag v3 with tagStandard41h12)")
endif()



catkin_package(
  CATKIN_DEPENDS
    roscpp
    sensor_msgs
    image_transport
    cv_bridge
)
pkg_check_modules(ZBAR REQUIRED zbar)
include_directories(
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${APRILTAG_INCLUDE_DIR}
  ${ZBAR_INCLUDE_DIRS}
)

add_executable(auto_contrast_node
  src/auto_contrast.cpp
)

target_link_libraries(auto_contrast_node
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
)

add_dependencies(auto_contrast_node
  ${catkin_EXPORTED_TARGETS}
)

add_executable(apriltag_detect_node src/apriltag_detect_node.cpp)
target_link_libraries(apriltag_detect_node
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
  ${APRILTAG_LIBRARY}
)
add_dependencies(apriltag_detect_node ${catkin_EXPORTED_TARGETS})



add_executable(qr_zbar_node
  src/qr_zbar_node.cpp
)

target_link_libraries(qr_zbar_node
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
  ${ZBAR_LIBRARIES}
)