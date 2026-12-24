# add_launch_test on a ROS domain of its own.
#
# colcon tests packages in parallel on one host. On a shared domain, a launch
# test receives the topics and the TF of the tests of other packages.
# run_test_isolated.py reserves a free ROS_DOMAIN_ID for the whole test, unless
# one is already set. Arguments are those of add_launch_test. The calling
# package needs a test_depend on ament_cmake_ros and launch_testing_ament_cmake.
function(neonavigation_add_isolated_launch_test filename)
  find_package(ament_cmake_ros REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test("${filename}"
    RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py"
    ENV "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST"
    ${ARGN})
endfunction()
