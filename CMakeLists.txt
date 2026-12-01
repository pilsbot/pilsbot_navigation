cmake_minimum_required(VERSION 3.8)
project(pilsbot_navigation)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # No license is chosen for this package yet (package.xml), so there is no
  # copyright notice to check. Remove this line once there is one.
  set(ament_cmake_copyright_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_perception_launch test/test_perception_launch.py)
  ament_add_pytest_test(test_local_costmap_launch test/test_local_costmap_launch.py)
  ament_add_pytest_test(test_costmaps_config test/test_costmaps_config.py)
  ament_add_pytest_test(test_mapping_launch test/test_mapping_launch.py)
  ament_add_pytest_test(test_localization_launch test/test_localization_launch.py)
  ament_add_pytest_test(test_track_heading test/test_track_heading.py)
  ament_add_pytest_test(test_rtabmap_origin test/test_rtabmap_origin.py)
  ament_add_pytest_test(test_track_agreement test/test_track_agreement.py)
  ament_add_pytest_test(test_localization_scenarios test/test_localization_scenarios.py)
  ament_add_pytest_test(test_spinning test/test_spinning.py)
  # The heading initialiser, first_fix_datum, gnss_odometry_guard and
  # rtabmap_map_offset as ROS nodes in the test process, each in its own
  # namespace, against fake navsat_transform (and rtabmap) services.
  ament_add_pytest_test(test_localization_nodes test/test_localization_nodes.py
    TIMEOUT 180)

  # Headless Gazebo runs: the frame test (one per cloud:= pipeline), the
  # costmap test, the mapping test (one per input:=) and the localisation
  # test (one per scenario). They skip themselves where Gazebo or
  # pilsbot_simulation (or, for the mapping test, rtabmap; for the
  # localisation test, robot_localization and citysim) is missing. Label
  # "gazebo":
  # `colcon test --ctest-args -LE gazebo` leaves them out.
  find_package(ament_cmake_ros REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  # RUNNER picks a free ROS_DOMAIN_ID. It goes before LABELS, which would
  # swallow it (add_launch_test does not know RUNNER).
  add_launch_test(test/test_frame.launch.py
    RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py"
    TIMEOUT 1200
    LABELS "launch_test;gazebo")
  add_launch_test(test/test_costmap.launch.py
    RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py"
    TIMEOUT 600
    LABELS "launch_test;gazebo")
  # The mapping test's own waits add up to 850 s per input, 1700 s for
  # both; the rest is for starting and stopping the sim twice.
  add_launch_test(test/test_mapping.launch.py
    RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py"
    TIMEOUT 2000
    LABELS "launch_test;gazebo")
  # Per backend and scenario (test/localization_scenarios.py) about 50 to 60
  # s of sim time in citysim_block, plus starting and stopping the sim: five
  # ekf runs without cameras (about 1 min each), four rtabmap runs with the
  # cameras and the reference EKF (about 3 min each): 1048 s in all on the
  # development machine (2026-12-01), 1323 s while it was busy with other
  # builds and tests. The timeout leaves more than twice that.
  add_launch_test(test/test_localization.launch.py
    RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py"
    TIMEOUT 3000
    LABELS "launch_test;gazebo")
endif()

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}/
)

# localization.launch.py's own nodes: the heading initialiser,
# first_fix_datum, the GNSS guard and rtabmap_map_offset (Python package
# pilsbot_navigation, scripts as executables).
ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS
  scripts/heading_initialiser.py
  scripts/first_fix_datum.py
  scripts/gnss_odometry_guard.py
  scripts/rtabmap_map_offset.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
