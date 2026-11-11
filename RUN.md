# How to launch (terminal commands only - explanations in [README.md](README.md))

## First time only: install and build
```bash
sudo apt update
sudo apt install -y git python3-colcon-common-extensions ros-humble-ros-gz ros-humble-xacro \
  ros-humble-robot-state-publisher ros-humble-rviz2 ros-humble-tf2-ros-py ros-humble-teleop-twist-keyboard \
  ros-humble-slam-toolbox ros-humble-nav2-map-server python3-opencv python3-numpy python3-scipy python3-pil python3-yaml \
  libeigen3-dev libccd-dev nlohmann-json3-dev libyaml-cpp-dev
git clone https://github.com/rohithmeti/ros2_agv_fleet.git ~/ros2_agv      # private: `gh auth login` first
cd ~/ros2_agv
source /opt/ros/humble/setup.bash
colcon build --symlink-install            # first build ~3-5 min
```

## Every new terminal
```bash
source ~/ros2_agv/install/setup.bash
```

## The fleet + fleet manager
```bash
ros2 launch agv_fleet fleet.launch.py                       # terminal 1: warehouse, 5 AGVs, navigation, RViz (wait for 5x "localised from tag")
ros2 launch fms_bringup fms.launch.py                       # terminal 2: fleet manager
ros2 run fms_bringup fms_status                             # terminal 3: live robot / task table
ros2 run fms_bringup fms_task delivery 128 57 --wait 3      # terminal 4: tasks
ros2 run fms_bringup fms_task patrol 99 137 --loops 2
ros2 run fms_bringup fms_task goto 57
ros2 run fms_bringup fms_task charge --robot agv2
```
Without the fleet manager: RViz buttons **agv1 goal ... agv5 goal**, or
`ros2 topic pub --once /agv3/agv/goal_node std_msgs/msg/Int32 "{data: 1}"`.

## One AGV
```bash
ros2 launch agv_tag_nav agv01_navigation.launch.py          # wait for "localised from tag 1"; RViz 2D Goal Pose -> click a tag
ros2 topic pub --once /agv/goal_node std_msgs/msg/Int32 "{data: 253}"      # or from the terminal (-1 = cancel)
```

## Stop
`Ctrl+C` in each terminal. Leftovers after a crash: `~/ros2_agv/src/agv_tag_nav/scripts/stop_all.sh`

## Other launches
```bash
ros2 launch agv_fleet fleet.launch.py count:=3 rviz:=false   # fewer robots, no RViz
ros2 launch agv_tag_nav agv01_mapping.launch.py              # map a world with SLAM
ros2 launch agv_v1_description sim_ign.launch.py             # Version 1 (old small room); see old_agv/README.md
```
