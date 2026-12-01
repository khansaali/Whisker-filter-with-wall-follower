I got result at whisker length- 1.25, whisker count -9 and 17 speed 1.0
# Whisker-filter-with-wall-follower
Ability to sense the environment
1	Simulator
docker exec -it f1tenth_gym_ros-sim-1 /bin/bash (to enter in the container)
source /opt/ros/foxy/setup.bash
source install/local_setup.bash
ros2 launch f1tenth_gym_ros gym_bridge_launch.py
2	ros2 run ftg_racer metrics_node --ros-args -p label:=tact_wall_R1.0_N9_v1.0 -p track:=levine
3	ros2 run ftg_racer whisker_filter --ros-args -p length:=1.0 -p count:=9
4	ros2 run ftg_racer wall_follower --ros-args -p length:=1.0 -p speed:=1.0

ros2 run ftg_racer progress_logger --ros-args -p label:=tact_wall_R1.0_N9_v1.0

in later runs of Part A, change only the first number (1.0, then 1.5, then 2.0). Keep the count at 9 and the speed at 1.0.

For Parts B and C

The other two parts don't use fixed values, because they depend on what Part A shows:

Part B: use the whisker length that worked best in Part A as the first number, and change the second number to 3, 5, then 17 (speed stays 1.0).
Part C: use the best length and the best count, and change the third number to 1.5, then 2.0.


