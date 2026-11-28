cmake_minimum_required(VERSION 3.8)
project(pilsbot_navigation)

find_package(ament_cmake REQUIRED)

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

  # Headless Gazebo runs: the frame test (one per cloud:= pipeline), the
  # costmap test and the mapping test (one per input:=). They skip
  # themselves where Gazebo or pilsbot_simulation (or, for the mapping
  # test, rtabmap) is missing. Label "gazebo":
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
endif()

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()
