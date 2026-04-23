# pi3_hw_bridge

Pi3 дээр ажиллах хамгийн хөнгөн ROS 2 bridge package.

Үүрэг:
- `/cmd_vel` subscribe хийх
- I2C `0x08` руу left/right PWM command илгээх
- I2C `0x08`-оос encoder унших
- I2C `0x68`-аас IMU унших
- `/odom`, `/imu/data` publish хийх

Ажиллуулах жишээ:

```bash
mkdir -p ~/pi3_ws/src
cp -r pi3_hw_bridge ~/pi3_ws/src/
cd ~/pi3_ws
source /opt/ros/<distro>/setup.bash
colcon build --packages-select pi3_hw_bridge
source install/setup.bash
ros2 launch pi3_hw_bridge pi3_hw_bridge.launch.py
```
