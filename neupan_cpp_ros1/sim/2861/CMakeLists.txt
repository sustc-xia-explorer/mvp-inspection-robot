# The 2861 planner is an independent offline target. Do not link it to the ROS node.
cmake_minimum_required(VERSION 3.16)
project(neupan_2861 LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(Eigen3 3.3 REQUIRED)
find_package(OsqpEigen REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(neupan_2861_core STATIC
  src/mlp.cpp src/robot.cpp src/dune.cpp src/nrmp.cpp src/initial_path.cpp
  src/pan.cpp src/neupan_planner.cpp src/dynamic_prediction.cpp src/tensor_io.cpp)
target_include_directories(neupan_2861_core PUBLIC include)
target_link_libraries(neupan_2861_core PUBLIC Eigen3::Eigen OsqpEigen::OsqpEigen yaml-cpp)
target_compile_options(neupan_2861_core PRIVATE -Wall -Wextra)
target_compile_definitions(neupan_2861_core PUBLIC NEUPAN_STAGE_TIMING)
add_executable(neupan_ros1_sim_backend tools/sim_backend.cpp)
target_link_libraries(neupan_ros1_sim_backend PRIVATE neupan_2861_core)

include(CTest)
if(BUILD_TESTING)
  find_package(GTest REQUIRED)
  add_executable(test_proximity_stop test/test_proximity_stop.cpp)
  target_include_directories(test_proximity_stop PRIVATE ../../src)
  target_link_libraries(test_proximity_stop PRIVATE neupan_2861_core GTest::gtest GTest::gtest_main)
  add_test(NAME proximity_stop COMMAND test_proximity_stop)
  add_executable(test_steering_feedback test/test_steering_feedback.cpp)
  target_link_libraries(test_steering_feedback PRIVATE neupan_2861_core GTest::gtest GTest::gtest_main)
  add_test(NAME steering_feedback COMMAND test_steering_feedback)
endif()

# Assemble the standalone validators with the repository's model, calibration
# and unchanged test utilities. All generated files stay in the build tree.
set(offline "${CMAKE_CURRENT_BINARY_DIR}/offline")
foreach(file IN ITEMS
    models/fw_mini.bin config/calibration/mid360s_angles_20261222.npz launch/fw_mini_tf.launch
    scripts/command_guard.py scripts/dynamic_obstacles.py scripts/fw_mini_sim_localization.py
    scripts/grid_astar.py scripts/rviz_sim.py scripts/simulation_test.py
    test/core_showcase.py test/validate_live_avoidance.py test/composite_v11/check_worlds.py
    test/tune_v11/evidence.py test/tune_v11/scene_clocks.py)
  configure_file("../../${file}" "${offline}/${file}" COPYONLY)
endforeach()
file(GLOB_RECURSE inputs CONFIGURE_DEPENDS RELATIVE "${CMAKE_CURRENT_SOURCE_DIR}"
  config/*.yaml fixtures/*.yaml scripts/*.py test/*.py)
foreach(file IN LISTS inputs)
  configure_file("${file}" "${offline}/${file}" COPYONLY)
endforeach()
configure_file(2861.yaml 2861.yaml COPYONLY)
