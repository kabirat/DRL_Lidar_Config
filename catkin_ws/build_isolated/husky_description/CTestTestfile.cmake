# CMake generated Testfile for 
# Source directory: /home/huskyreuse/catkin_ws/src/lidar_drl/catkin_ws/src/Husky/husky_description
# Build directory: /home/huskyreuse/catkin_ws/src/lidar_drl/catkin_ws/build_isolated/husky_description
# 
# This file includes the relevant testing commands required for 
# testing this directory and lists subdirectories to be tested as well.
add_test(_ctest_husky_description_roslaunch-check_launch "/home/huskyreuse/catkin_ws/src/lidar_drl/catkin_ws/build_isolated/husky_description/catkin_generated/env_cached.sh" "/usr/bin/python3" "/opt/ros/noetic/share/catkin/cmake/test/run_tests.py" "/home/huskyreuse/catkin_ws/src/lidar_drl/catkin_ws/build_isolated/husky_description/test_results/husky_description/roslaunch-check_launch.xml" "--return-code" "/usr/bin/cmake -E make_directory /home/huskyreuse/catkin_ws/src/lidar_drl/catkin_ws/build_isolated/husky_description/test_results/husky_description" "/opt/ros/noetic/share/roslaunch/cmake/../scripts/roslaunch-check -o \"/home/huskyreuse/catkin_ws/src/lidar_drl/catkin_ws/build_isolated/husky_description/test_results/husky_description/roslaunch-check_launch.xml\" \"/home/huskyreuse/catkin_ws/src/lidar_drl/catkin_ws/src/Husky/husky_description/launch\" ")
set_tests_properties(_ctest_husky_description_roslaunch-check_launch PROPERTIES  _BACKTRACE_TRIPLES "/opt/ros/noetic/share/catkin/cmake/test/tests.cmake;160;add_test;/opt/ros/noetic/share/roslaunch/cmake/roslaunch-extras.cmake;66;catkin_run_tests_target;/home/huskyreuse/catkin_ws/src/lidar_drl/catkin_ws/src/Husky/husky_description/CMakeLists.txt;10;roslaunch_add_file_check;/home/huskyreuse/catkin_ws/src/lidar_drl/catkin_ws/src/Husky/husky_description/CMakeLists.txt;0;")
subdirs("gtest")
