source /opt/ros/jazzy/setup.bash
source /home/erdenebat/Desktop/mobile_robot_sim/.colcon/install/setup.bash
source /home/erdenebat/ros2_cyclone_env.sh
ros2 run nav2_map_server map_saver_cli -f /home/erdenebat/Desktop/robot_backend/data/maps/office_real_v2
