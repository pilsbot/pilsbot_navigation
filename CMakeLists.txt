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
  ament_add_pytest_test(test_gnss_motion_gate test/test_gnss_motion_gate.py)
  # The heading initialiser, first_fix_datum, gnss_odometry_guard,
  # gnss_motion_gate and rtabmap_map_offset as ROS nodes in the test process, each in its own
  # namespace, against fake navsat_transform (and rtabmap) services.
  ament_add_pytest_test(test_localization_nodes test/test_localization_nodes.py
    TIMEOUT 180)
  # The bag replay: which topics and transforms it plays (no ROS graph),
  # replay.launch.py expanded for bags written in the test, bag_tf_filter
  # as a node in the test process, and the covariances it replays with
  # (rules, and bag_covariances as a node).
  ament_add_pytest_test(test_bag_replay test/test_bag_replay.py)
  ament_add_pytest_test(test_replay_launch test/test_replay_launch.py)
  ament_add_pytest_test(test_bag_tf_filter_node test/test_bag_tf_filter_node.py
    TIMEOUT 120)
  ament_add_pytest_test(test_bag_covariances test/test_bag_covariances.py
    TIMEOUT 120)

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
  # Per backend and scenario (test/localization_scenarios.py) about 45 to 60
  # s of sim time in citysim_block (long_standing 112 s), plus starting and
  # stopping the sim: eleven ekf runs without cameras (about 1 min each, 2
  # for long_standing): 845 s; eight rtabmap runs with the cameras (the sim
  # at about 0.2 of real time) and the reference EKF (4 to 5.5 min each,
  # 10.5 for long_standing): 2636 s; 3481 s in all on the development
  # machine (2026-12-02). PILSBOT_LOCALIZATION_BACKENDS=ekf (or rtabmap)
  # runs one backend. The timeout leaves more than twice the whole.
  add_launch_test(test/test_localization.launch.py
    RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py"
    TIMEOUT 7200
    LABELS "launch_test;gazebo")
  # The replay test: replay.launch.py on the bag in test/data (recorded in
  # the sim), as a Kohlfahrt log from the Humble robot, as a converted
  # legacy log and without /joint_states. No Gazebo; the bag plays 83 s per scenario. It skips
  # itself where robot_localization, robot_state_publisher or
  # pilsbot_description is missing.
  add_launch_test(test/test_replay.launch.py
    RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py"
    TIMEOUT 1200
    LABELS "launch_test")
  # Record and replay: records a new bag in the sim with
  # test/replay_fixture/record_fixture.launch.py and runs the replay test on
  # it. About two minutes to record, three scenarios to replay.
  ament_add_ros_isolated_pytest_test(test_record_and_replay test/test_record_and_replay.py
    TIMEOUT 2400)
  set_tests_properties(test_record_and_replay PROPERTIES LABELS "gazebo")
endif()

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}/
)

# localization.launch.py's own nodes: the heading initialiser,
# first_fix_datum, the GNSS guard and rtabmap_map_offset; mapping.launch.py's
# GNSS motion gate (gps:=true); replay.launch.py's
# bag_tf_filter and bag_covariances (Python package pilsbot_navigation,
# scripts as executables).
ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS
  scripts/heading_initialiser.py
  scripts/first_fix_datum.py
  scripts/gnss_odometry_guard.py
  scripts/gnss_motion_gate.py
  scripts/rtabmap_map_offset.py
  scripts/bag_tf_filter.py
  scripts/bag_covariances.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
