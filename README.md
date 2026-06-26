# CV Line follower

## Description
Project for studying robot programming. Turtlebot rides in Gazebo simulator following a line by camera controlled by claasic PID, adaptive PID and SMC-controller.
Technologies: Python, OpenCV, Gazebo, ROS2.

## Installation

```bash
# 1. Download 
cd ~/{your directory}
git clone -b master --single-branch https://github.com/bochinsky/turtlebot3_study.git

# 2. Build 
colcon build --symlink-install

# 3. Install additional dependencies 
pip3 install numpy opencv-python

# 4. Connect environment
source /opt/ros/jazzy/setup.bash
source ~/{your directory}/install/setup.bash

# 5. Add to bashrc
echo "source ~/turtlebot3_ws/install/setup.bash" >> ~/.bashrc
source ~/.bashrc


```

## Launch

```bash
# 1. cd ~/{your directory}
# 2. Choose bot with camera
export TURTLEBOT3_MODEL=burger_cam
# 3. LAunch simulation
ros2 launch turtlebot3_gazebo my_world.launch.py
# 4. (In new terminal)
cd ~/{your directory}
python3 ~/{your directory}/turtlebot3_gazebo/src/line_follower.py
# 5. Enjoy! :)
```
## Demonstration
Classic PID-controller

<div align="center">
<img src="docs/videos/demo.gif" alt="Line following demonstration" width="800">
</div>

Adaptive PID-controller

<div align="center">
<img src="docs/videos/demo_adaptive_pid.gif" alt="Line following demonstration" width="800">
</div>

SMC-controller

<div align="center">
<img src="docs/videos/demo_smc.gif" alt="Line following demonstration" width="800">
</div>

## License
Educational project. Based on project - [turtlebot3](https://github.com/ROBOTIS-GIT/turtlebot3)
