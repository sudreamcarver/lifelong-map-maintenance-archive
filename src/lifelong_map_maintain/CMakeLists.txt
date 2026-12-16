cmake_minimum_required(VERSION 3.0.2)
project(lifelong_map_maintain)

add_compile_options(-std=c++14 -Wall -Wextra -Wpedantic)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  nav_msgs
  roscpp
  sensor_msgs
  std_msgs
  std_srvs
  tf2
  tf2_geometry_msgs
  tf2_ros
)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES lifelong_map_maintain_core
  CATKIN_DEPENDS geometry_msgs nav_msgs roscpp sensor_msgs std_msgs std_srvs tf2 tf2_geometry_msgs tf2_ros
)

include_directories(include ${catkin_INCLUDE_DIRS})

add_library(lifelong_map_maintain_core src/core.cpp)
add_dependencies(lifelong_map_maintain_core ${catkin_EXPORTED_TARGETS})
target_link_libraries(lifelong_map_maintain_core ${catkin_LIBRARIES})

add_executable(lifelong_map_update_node src/lifelong_map_update_node.cpp)
add_dependencies(lifelong_map_update_node ${catkin_EXPORTED_TARGETS})
target_link_libraries(lifelong_map_update_node lifelong_map_maintain_core ${catkin_LIBRARIES})

install(TARGETS lifelong_map_maintain_core lifelong_map_update_node
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY include/${PROJECT_NAME}/ DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})
install(DIRECTORY config launch maps models rviz worlds
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
catkin_install_python(PROGRAMS
  scripts/stefanini_output_adapter.py
  scripts/baseline_map_node.py
  scripts/create_run_manifest.py
  scripts/capture_effective_params.py
  scripts/box_experiment_evaluator.py
  scripts/compare_maps.py
  scripts/ground_truth_logger.py
  scripts/offline_evaluator.py
  scripts/persistent_object_removal_controller.py
  scripts/session_logger.py
  scripts/tf_filter_relay.py
  scripts/validate_algorithm_config.py
  scripts/validate_run_artifacts.py
  scripts/run_experiment.py
  scripts/temporal_object_controller.py
  scripts/waypoint_patrol.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(FILES scripts/experiment_common.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(test_core test/test_core.cpp)
  if(TARGET test_core)
    target_link_libraries(test_core lifelong_map_maintain_core ${catkin_LIBRARIES})
  endif()
  catkin_add_nosetests(test/test_offline_evaluator.py)
  catkin_add_nosetests(test/test_validate_run_artifacts.py)
endif()
