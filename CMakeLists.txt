cmake_minimum_required(VERSION 3.16)
project(orbslam3 CXX C)

# ==============================================================================
# Unified ORB_SLAM3 + ROS2 wrapper build
# All ORB_SLAM3 library sources are under Thirdparty/ORB_SLAM3/
# No external ORB_SLAM3 installation needed.
# ==============================================================================

# Updated for ROS2 Jazzy with Ubuntu 24 (Python 3.12)
set(ENV{PYTHONPATH} "/opt/ros/jazzy/lib/python3.12/site-packages/")

# C++17 required by ORB_SLAM3
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

add_definitions(-DCOMPILEDWITHC17)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -Wall -O3")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall -O3")
set(CMAKE_C_FLAGS_RELEASE "${CMAKE_C_FLAGS_RELEASE} -march=native")
set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} -march=native")

# Path to the embedded ORB_SLAM3 library sources
set(ORB_SLAM3_DIR ${CMAKE_CURRENT_SOURCE_DIR}/Thirdparty/ORB_SLAM3)

# =========================== Find dependencies ================================

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(message_filters REQUIRED)

find_package(OpenCV 4.4 REQUIRED)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(Pangolin REQUIRED)
find_package(Boost REQUIRED COMPONENTS serialization system)
find_package(OpenSSL REQUIRED)

# ========================= Build DBoW2 library ================================

set(DBOW2_DIR ${ORB_SLAM3_DIR}/Thirdparty/DBoW2)

add_library(DBoW2 SHARED
  ${DBOW2_DIR}/DBoW2/BowVector.cpp
  ${DBOW2_DIR}/DBoW2/FORB.cpp
  ${DBOW2_DIR}/DBoW2/FeatureVector.cpp
  ${DBOW2_DIR}/DBoW2/ScoringObject.cpp
  ${DBOW2_DIR}/DUtils/Random.cpp
  ${DBOW2_DIR}/DUtils/Timestamp.cpp
)
target_include_directories(DBoW2 PUBLIC
  ${DBOW2_DIR}
)
target_link_libraries(DBoW2 ${OpenCV_LIBS})

# =========================== Build g2o library ================================

set(G2O_DIR ${ORB_SLAM3_DIR}/Thirdparty/g2o)

add_library(g2o SHARED
  # types
  ${G2O_DIR}/g2o/types/types_sba.cpp
  ${G2O_DIR}/g2o/types/types_six_dof_expmap.cpp
  ${G2O_DIR}/g2o/types/types_seven_dof_expmap.cpp
  # core
  ${G2O_DIR}/g2o/core/hyper_graph_action.cpp
  ${G2O_DIR}/g2o/core/hyper_graph.cpp
  ${G2O_DIR}/g2o/core/marginal_covariance_cholesky.cpp
  ${G2O_DIR}/g2o/core/matrix_structure.cpp
  ${G2O_DIR}/g2o/core/batch_stats.cpp
  ${G2O_DIR}/g2o/core/parameter.cpp
  ${G2O_DIR}/g2o/core/cache.cpp
  ${G2O_DIR}/g2o/core/optimizable_graph.cpp
  ${G2O_DIR}/g2o/core/solver.cpp
  ${G2O_DIR}/g2o/core/optimization_algorithm_factory.cpp
  ${G2O_DIR}/g2o/core/estimate_propagator.cpp
  ${G2O_DIR}/g2o/core/factory.cpp
  ${G2O_DIR}/g2o/core/sparse_optimizer.cpp
  ${G2O_DIR}/g2o/core/hyper_dijkstra.cpp
  ${G2O_DIR}/g2o/core/parameter_container.cpp
  ${G2O_DIR}/g2o/core/optimization_algorithm.cpp
  ${G2O_DIR}/g2o/core/optimization_algorithm_with_hessian.cpp
  ${G2O_DIR}/g2o/core/optimization_algorithm_levenberg.cpp
  ${G2O_DIR}/g2o/core/optimization_algorithm_gauss_newton.cpp
  ${G2O_DIR}/g2o/core/jacobian_workspace.cpp
  ${G2O_DIR}/g2o/core/robust_kernel.cpp
  ${G2O_DIR}/g2o/core/robust_kernel_factory.cpp
  ${G2O_DIR}/g2o/core/robust_kernel_impl.cpp
  # stuff
  ${G2O_DIR}/g2o/stuff/timeutil.cpp
  ${G2O_DIR}/g2o/stuff/os_specific.c
  ${G2O_DIR}/g2o/stuff/string_tools.cpp
  ${G2O_DIR}/g2o/stuff/property.cpp
)
target_include_directories(g2o PUBLIC
  ${G2O_DIR}
  ${G2O_DIR}/g2o/core
  ${G2O_DIR}/g2o/types
  ${G2O_DIR}/g2o/stuff
  ${EIGEN3_INCLUDE_DIR}
)

# ========================= Build ORB_SLAM3 library ============================

add_library(ORB_SLAM3 SHARED
  ${ORB_SLAM3_DIR}/src/System.cc
  ${ORB_SLAM3_DIR}/src/Tracking.cc
  ${ORB_SLAM3_DIR}/src/LocalMapping.cc
  ${ORB_SLAM3_DIR}/src/LoopClosing.cc
  ${ORB_SLAM3_DIR}/src/ORBextractor.cc
  ${ORB_SLAM3_DIR}/src/ORBmatcher.cc
  ${ORB_SLAM3_DIR}/src/FrameDrawer.cc
  ${ORB_SLAM3_DIR}/src/Converter.cc
  ${ORB_SLAM3_DIR}/src/MapPoint.cc
  ${ORB_SLAM3_DIR}/src/KeyFrame.cc
  ${ORB_SLAM3_DIR}/src/Atlas.cc
  ${ORB_SLAM3_DIR}/src/Map.cc
  ${ORB_SLAM3_DIR}/src/MapDrawer.cc
  ${ORB_SLAM3_DIR}/src/Optimizer.cc
  ${ORB_SLAM3_DIR}/src/Frame.cc
  ${ORB_SLAM3_DIR}/src/KeyFrameDatabase.cc
  ${ORB_SLAM3_DIR}/src/Sim3Solver.cc
  ${ORB_SLAM3_DIR}/src/Viewer.cc
  ${ORB_SLAM3_DIR}/src/ImuTypes.cc
  ${ORB_SLAM3_DIR}/src/G2oTypes.cc
  ${ORB_SLAM3_DIR}/src/CameraModels/Pinhole.cpp
  ${ORB_SLAM3_DIR}/src/CameraModels/KannalaBrandt8.cpp
  ${ORB_SLAM3_DIR}/src/OptimizableTypes.cpp
  ${ORB_SLAM3_DIR}/src/MLPnPsolver.cpp
  ${ORB_SLAM3_DIR}/src/GeometricTools.cc
  ${ORB_SLAM3_DIR}/src/TwoViewReconstruction.cc
  ${ORB_SLAM3_DIR}/src/Config.cc
  ${ORB_SLAM3_DIR}/src/Settings.cc
)
target_include_directories(ORB_SLAM3 PUBLIC
  ${ORB_SLAM3_DIR}
  ${ORB_SLAM3_DIR}/include
  ${ORB_SLAM3_DIR}/include/CameraModels
  ${ORB_SLAM3_DIR}/Thirdparty/Sophus
  ${EIGEN3_INCLUDE_DIR}
  ${Pangolin_INCLUDE_DIRS}
  ${Boost_INCLUDE_DIRS}
)
target_link_libraries(ORB_SLAM3
  DBoW2
  g2o
  ${OpenCV_LIBS}
  ${EIGEN3_LIBS}
  ${Pangolin_LIBRARIES}
  ${Boost_LIBRARIES}
  OpenSSL::Crypto
)

# ========================= ROS2 node common setup =============================

set(ROS2_DEPENDENCIES
  rclcpp
  sensor_msgs
  cv_bridge
  message_filters
)

include_directories(
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

# ========================= Build monocular node ===============================

add_executable(mono
  src/monocular/mono.cpp
  src/monocular/monocular-slam-node.cpp
)
ament_target_dependencies(mono ${ROS2_DEPENDENCIES})
target_link_libraries(mono ORB_SLAM3 ${OpenCV_LIBS})

# ========================= Build RGBD node ====================================

add_executable(rgbd
  src/rgbd/rgbd.cpp
  src/rgbd/rgbd-slam-node.cpp
)
ament_target_dependencies(rgbd ${ROS2_DEPENDENCIES})
target_link_libraries(rgbd ORB_SLAM3 ${OpenCV_LIBS})

add_executable(rgbd_replay rgb-map/replay_orb_rgbd.cpp)
target_link_libraries(rgbd_replay ORB_SLAM3 ${OpenCV_LIBS})

# ========================= Build stereo node ==================================

add_executable(stereo
  src/stereo/stereo.cpp
  src/stereo/stereo-slam-node.cpp
)
ament_target_dependencies(stereo ${ROS2_DEPENDENCIES})
target_link_libraries(stereo ORB_SLAM3 ${OpenCV_LIBS})

# ========================= Build stereo-inertial node =========================

add_executable(stereo-inertial
  src/stereo-inertial/stereo-inertial.cpp
  src/stereo-inertial/stereo-inertial-node.cpp
)
ament_target_dependencies(stereo-inertial ${ROS2_DEPENDENCIES})
target_link_libraries(stereo-inertial ORB_SLAM3 ${OpenCV_LIBS})

# ========================= Install ============================================

install(TARGETS mono rgbd rgbd_replay stereo stereo-inertial
  DESTINATION lib/${PROJECT_NAME})

# Install the shared libraries so they are found at runtime
install(TARGETS ORB_SLAM3 DBoW2 g2o
  LIBRARY DESTINATION lib)

install(PROGRAMS
  scripts/tum_publisher.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config vocabulary
  DESTINATION share/${PROJECT_NAME}
)

# datasets/ holds multi-gigabyte third-party sequences (e.g. the TUM RGB-D
# freiburg3 set, ~1.5 GB / ~5100 files). Installing it as a normal DIRECTORY
# copies the whole thing into install/, and --symlink-install instead recreates
# one symlink per frame on every build. Link the directory once instead:
# instant, no duplication, and the data survives rebuilds untouched.
install(CODE "
  set(_ds_src \"${CMAKE_CURRENT_SOURCE_DIR}/datasets\")
  set(_ds_dst \"\${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/datasets\")
  file(MAKE_DIRECTORY \"\${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}\")
  if(IS_SYMLINK \"\${_ds_dst}\")
    file(REMOVE \"\${_ds_dst}\")
  elseif(EXISTS \"\${_ds_dst}\")
    file(REMOVE_RECURSE \"\${_ds_dst}\")
  endif()
  file(CREATE_LINK \"\${_ds_src}\" \"\${_ds_dst}\" SYMBOLIC)
  message(STATUS \"orbslam3: datasets symlinked -> \${_ds_src}\")
")

ament_package()

