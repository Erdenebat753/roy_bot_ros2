  cmake_minimum_required(VERSION 3.8)
project(mobile_robot_sim)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch meshes urdf worlds rviz
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/common.sh
    scripts/run_gazebo.sh
    scripts/run_hw_mapping.sh
    scripts/run_hw_auto_mapping.sh
    scripts/global_localize_hw.sh
    scripts/reset_hw_odom.sh
    scripts/save_hw_map.sh
    scripts/activate_hw_map.sh
    scripts/run_rviz.sh
    scripts/run_teleop.sh
    scripts/run_fake_sensors.sh
    scripts/run_nav2_slam.sh
    scripts/run_robot.sh
    scripts/run_robot_hw.sh
    scripts/run_robot_hw_depth_filtered.sh
    scripts/run_pi5_person_follow.sh
    scripts/run_saved_map_nav.sh
    scripts/run_saved_map_nav_hw.sh
    scripts/run_saved_map_nav_dwb.sh
    scripts/run_saved_map_nav_rpp.sh
    scripts/send_cmd_vel.sh
    scripts/status_pi5_person_follow.sh
    scripts/stop_robot.sh
    scripts/stop_pi5_person_follow.sh
    scripts/test_robot_hw.sh
    scripts/watch_robot_state_publisher.sh
    scripts/deploy_pi5_depth_filter.sh
    scripts/fake_sensors.py
  DESTINATION share/${PROJECT_NAME}/scripts
)

install(
  PROGRAMS
    scripts/cmd_vel_relay.py
    scripts/exploration_manager.py
    scripts/pi5_follow_remote.py
    scripts/robot_hw_bridge.py
    scripts/watch_cmd_vel.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
