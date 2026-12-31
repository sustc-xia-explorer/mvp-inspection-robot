cmake_minimum_required(VERSION 3.16)
project(neupan_cpp_ros1)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
find_package(catkin REQUIRED COMPONENTS
  roscpp rospy roslib sensor_msgs nav_msgs geometry_msgs visualization_msgs
  std_msgs std_srvs diagnostic_msgs tf2 tf2_ros)
# Package-local core supports both kinematics; archived ../libneupan stays frozen.
option(NEUPAN_ROS1_CORE_TESTS "Build core tests" ${CATKIN_ENABLE_TESTING})
add_subdirectory(core)
catkin_package(CATKIN_DEPENDS
  roscpp rospy roslib sensor_msgs nav_msgs geometry_msgs visualization_msgs
  std_msgs std_srvs diagnostic_msgs tf2 tf2_ros)
add_executable(neupan_node src/neupan_node.cpp)
# Same scan callbacks as navigation, compiled with a sensor-only entry point.
add_executable(neupan_confirmation_node src/neupan_node.cpp)
target_compile_definitions(neupan_confirmation_node PRIVATE NEUPAN_CONFIRMATION_ONLY=1)
add_executable(astar_global_node src/astar_global_node.cpp)
target_include_directories(astar_global_node PRIVATE ${catkin_INCLUDE_DIRS})
target_link_libraries(astar_global_node PRIVATE ${catkin_LIBRARIES} yaml-cpp)
if(catkin_EXPORTED_TARGETS)
  add_dependencies(astar_global_node ${catkin_EXPORTED_TARGETS})
endif()
option(NEUPAN_BUILD_LIVOX_FILTER "Build the hardware-only Livox CustomMsg local-cloud filter" OFF)
if(NEUPAN_BUILD_LIVOX_FILTER)
  find_package(livox_ros_driver2 REQUIRED)
  add_executable(livox_local_filter_node src/livox_local_filter_node.cpp)
  target_include_directories(livox_local_filter_node PRIVATE ${catkin_INCLUDE_DIRS} ${livox_ros_driver2_INCLUDE_DIRS})
  target_link_libraries(livox_local_filter_node PRIVATE ${catkin_LIBRARIES})
  if(livox_ros_driver2_EXPORTED_TARGETS)
    add_dependencies(livox_local_filter_node ${livox_ros_driver2_EXPORTED_TARGETS})
  endif()
  install(TARGETS livox_local_filter_node RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
endif()
option(NEUPAN_BUILD_GO2_BRIDGE "Build the hardware-only Unitree Go2 SDK2 bridge" OFF)
if(NEUPAN_BUILD_GO2_BRIDGE)
  find_package(Threads REQUIRED)
  find_package(unitree_sdk2 CONFIG REQUIRED)
  add_executable(go2_sdk_bridge src/go2_sdk_bridge.cpp)
  target_include_directories(go2_sdk_bridge PRIVATE ${catkin_INCLUDE_DIRS})
  target_link_libraries(go2_sdk_bridge PRIVATE ${catkin_LIBRARIES} unitree_sdk2)
  if(catkin_EXPORTED_TARGETS)
    add_dependencies(go2_sdk_bridge ${catkin_EXPORTED_TARGETS})
  endif()
  install(TARGETS go2_sdk_bridge RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
endif()
foreach(node neupan_node neupan_confirmation_node)
  target_include_directories(${node} PRIVATE ${catkin_INCLUDE_DIRS})
  target_link_libraries(${node} PRIVATE neupan_ros1_core ${catkin_LIBRARIES})
  if(catkin_EXPORTED_TARGETS)
    add_dependencies(${node} ${catkin_EXPORTED_TARGETS})
  endif()
endforeach()
catkin_install_python(PROGRAMS scripts/smoke_test.py scripts/simulation_test.py scripts/rviz_sim.py
  scripts/command_guard.py scripts/fw_mini_bridge.py scripts/planar_kinematics.py
  scripts/hardware_command_guard.py scripts/fw_mini_hardware_bridge.py scripts/fw_mini_2861.py
  scripts/fw_mini_ultrasonic_cloud.py scripts/fw_mini_ultrasonic_view.py scripts/fw_mini_fusion.py
  scripts/dual_ackermann_plant.py
  scripts/dynamic_obstacles.py scripts/fw_mini_sim_sensor.py scripts/fw_mini_sim_localization.py scripts/fw_mini_sim_ros.py
  scripts/dual_ackermann_hardware.py
  scripts/dual_ackermann_global.py
  scripts/grid_astar.py scripts/occupancy_grid_world.py scripts/cloud_grid_mapping.py
  scripts/fastlio_grid_map.py scripts/fw_mini_global_planner.py
  scripts/map_bundle.py scripts/saved_map_navigation.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(TARGETS neupan_node neupan_confirmation_node neupan_ros1_sim_backend astar_global_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch config models rviz DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
if(CATKIN_ENABLE_TESTING)
  add_executable(test_near_obstacle_filter test/test_near_obstacle_filter.cpp)
  add_test(NAME test_near_obstacle_filter COMMAND test_near_obstacle_filter)
endif()
# The older ROS2 launch and test files are kept for reference.
