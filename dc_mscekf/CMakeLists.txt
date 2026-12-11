cmake_minimum_required(VERSION 3.0.2)
project(dc_mscekf)

add_compile_options(-std=c++14 -Wall -Wextra)

find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED)
find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  roscpp
  rostime
  sensor_msgs
  std_msgs
  std_srvs
  swarm_msgs
)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES dc_mscekf_core dc_mscekf_node_lib
  CATKIN_DEPENDS geometry_msgs roscpp rostime sensor_msgs std_msgs std_srvs swarm_msgs
  DEPENDS EIGEN3 Boost
)

catkin_install_python(PROGRAMS
  scripts/check_hover_gravity.py
  scripts/calibrate_edge_noise.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

include_directories(
  include
  ${EIGEN3_INCLUDE_DIRS}
  ${Boost_INCLUDE_DIRS}
  ${catkin_INCLUDE_DIRS}
)

# MSC 滤波核心：针孔相机、球体切边观测模型、世界系 MSC EKF。
add_library(dc_mscekf_core
  src/filter/camera_model.cpp
  src/filter/sphere_edge_model.cpp
  src/filter/msc_filter.cpp
)
add_dependencies(dc_mscekf_core ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(dc_mscekf_core Eigen3::Eigen ${catkin_LIBRARIES})

# ROS 节点：检测框/IMU 回调、延迟补偿与话题输出。
add_library(dc_mscekf_node_lib
  src/node/bbox_filter_node.cpp
)
add_dependencies(dc_mscekf_node_lib ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(dc_mscekf_node_lib dc_mscekf_core ${catkin_LIBRARIES})

add_executable(bbox_msc_delay_ekf_node src/node/main.cpp)
add_dependencies(bbox_msc_delay_ekf_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(bbox_msc_delay_ekf_node dc_mscekf_node_lib ${catkin_LIBRARIES})

if(CATKIN_ENABLE_TESTING)
  # test/legacy 内置 LosDreamer dc_s2ekf_offline_v1 的 S2 滤波器，仅供 T2/T3 与旧 S2 的一致性对照。
  catkin_add_gtest(test_msc_filter
    test/test_msc_filter.cpp
    test/legacy/dc_s2ekf_offline_v1/s2_filter.cpp
  )
  if(TARGET test_msc_filter)
    target_include_directories(test_msc_filter PRIVATE test/legacy/dc_s2ekf_offline_v1/include)
    target_link_libraries(test_msc_filter dc_mscekf_core ${catkin_LIBRARIES})
  endif()
  catkin_add_gtest(test_msc_geometry test/test_geometry.cpp)
  if(TARGET test_msc_geometry)
    target_link_libraries(test_msc_geometry dc_mscekf_core ${catkin_LIBRARIES})
  endif()
  catkin_add_gtest(test_msc_kinematics test/test_kinematics_history.cpp)
  if(TARGET test_msc_kinematics)
    target_link_libraries(test_msc_kinematics ${catkin_LIBRARIES})
  endif()
endif()

install(TARGETS dc_mscekf_core dc_mscekf_node_lib bbox_msc_delay_ekf_node
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)

install(DIRECTORY launch config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
