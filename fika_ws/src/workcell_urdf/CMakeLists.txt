cmake_minimum_required(VERSION 3.8)
project(workcell_urdf)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

# Install directories to share/${PROJECT_NAME}
install(
  DIRECTORY config launch meshes rviz scripts srdf textures urdf
  DESTINATION share/${PROJECT_NAME}
)

# Install executable python and bash scripts
install(
  PROGRAMS
    scripts/read_only_joint_mirror.py
    scripts/extract_robot_calibrations.sh
    scripts/robotiq_gripper_bridge.py
    scripts/fika_sequence_orchestrator.py
    scripts/record_workcell_waypoints.py
    scripts/play_recorded_sequence.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
