cmake_minimum_required(VERSION 3.5)
project(orbslam3)

# You should set the PYTHONPATH to your own python site-packages path
# Updated for ROS2 Jazzy with Ubuntu 24 (Python 3.12)
set(ENV{PYTHONPATH} "/opt/ros/jazzy/lib/python3.12/site-packages/")

set(CMAKE_MODULE_PATH ${CMAKE_MODULE_PATH} ${CMAKE_CURRENT_SOURCE_DIR}/CMakeModules)

# Default to C++17 for ROS2 Jazzy compatibility
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(message_filters REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Pangolin REQUIRED)
find_package(ORB_SLAM3 REQUIRED)

# Define executable dependencies
set(DEPENDENCIES
  rclcpp
  sensor_msgs
  cv_bridge
  message_filters
  OpenCV
  Pangolin
)

# Common source directories
include_directories(
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

# Build monocular node
add_executable(mono
  src/monocular/mono.cpp
  src/monocular/monocular-slam-node.cpp
)
ament_target_dependencies(mono ${DEPENDENCIES})
target_include_directories(mono PRIVATE
  ${ORB_SLAM3_ROOT_DIR}
  ${ORB_SLAM3_ROOT_DIR}/include
  ${ORB_SLAM3_ROOT_DIR}/include/CameraModels
  ${ORB_SLAM3_ROOT_DIR}/Thirdparty/Sophus
)
target_link_libraries(mono
  ${ORB_SLAM3_LIBRARIES}
  ${OpenCV_LIBS}
)

# Build RGBD node
add_executable(rgbd
  src/rgbd/rgbd.cpp
  src/rgbd/rgbd-slam-node.cpp
)
ament_target_dependencies(rgbd ${DEPENDENCIES})
target_include_directories(rgbd PRIVATE
  ${ORB_SLAM3_ROOT_DIR}
  ${ORB_SLAM3_ROOT_DIR}/include
  ${ORB_SLAM3_ROOT_DIR}/include/CameraModels
  ${ORB_SLAM3_ROOT_DIR}/Thirdparty/Sophus
)
target_link_libraries(rgbd
  ${ORB_SLAM3_LIBRARIES}
  ${OpenCV_LIBS}
)

# Build stereo node
add_executable(stereo
  src/stereo/stereo.cpp
  src/stereo/stereo-slam-node.cpp
)
ament_target_dependencies(stereo ${DEPENDENCIES})
target_include_directories(stereo PRIVATE
  ${ORB_SLAM3_ROOT_DIR}
  ${ORB_SLAM3_ROOT_DIR}/include
  ${ORB_SLAM3_ROOT_DIR}/include/CameraModels
  ${ORB_SLAM3_ROOT_DIR}/Thirdparty/Sophus
)
target_link_libraries(stereo
  ${ORB_SLAM3_LIBRARIES}
  ${OpenCV_LIBS}
)

# Build stereo-inertial node
add_executable(stereo-inertial
  src/stereo-inertial/stereo-inertial.cpp
  src/stereo-inertial/stereo-inertial-node.cpp
)
ament_target_dependencies(stereo-inertial ${DEPENDENCIES})
target_include_directories(stereo-inertial PRIVATE
  ${ORB_SLAM3_ROOT_DIR}
  ${ORB_SLAM3_ROOT_DIR}/include
  ${ORB_SLAM3_ROOT_DIR}/include/CameraModels
  ${ORB_SLAM3_ROOT_DIR}/Thirdparty/Sophus
)
target_link_libraries(stereo-inertial
  ${ORB_SLAM3_LIBRARIES}
  ${OpenCV_LIBS}
)

# Install executables
install(TARGETS mono rgbd stereo stereo-inertial
  DESTINATION lib/${PROJECT_NAME})

# Install python scripts
install(PROGRAMS
  scripts/tum_publisher.py
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch files, configs, and vocabulary
install(DIRECTORY launch config vocabulary
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

