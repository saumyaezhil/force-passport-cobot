# Gazebo simulations for both papers (ROS 2 Humble, Ubuntu 22.04, Gazebo classic)

STATUS: the algorithm code (core.py in each package) was tested off-line: Paper 1's core reproduces the Python
simulator exactly on 16 missions; Paper 2's controller logic was run against a stub plant. The ROS and Gazebo
parts (launch files, worlds, nodes) have NOT been run on a machine with Gazebo - expect a few fixes on first run.

## Build
    sudo apt install ros-humble-gazebo-ros-pkgs ros-humble-turtlebot3-gazebo ros-humble-gazebo-msgs python3-colcon-common-extensions
    cd ros2_ws && colcon build --symlink-install && source install/setup.bash
    export TURTLEBOT3_MODEL=waffle

## Paper 1: three TurtleBot3 robots, fixed vs adaptive margin
    ros2 launch multi_robot_safety inspection.launch.py seed:=1000 mode:=adaptive          # with GUI, one mission
    ros2 launch multi_robot_safety inspection.launch.py seed:=1000 mode:=fixed gui:=false
    ros2 launch multi_robot_safety inspection.launch.py seed:=1000 mode:=adaptive keepout_time:=8.0   # keep-out zone mid-mission
    ./src/multi_robot_safety/scripts/run_batch.sh 1000 1019 1.0     # 20 missions x 2 modes, prints a summary
Each run appends a row to ~/results_p1.csv (collisions, completion, time, minimum separation).
If robots start in the wrong place, add odom_is_world:=true (depends on how the TurtleBot3 odometry plugin is set).

## Paper 2: pull-out of a peg with fixed vs passport limit
    ros2 launch force_passport_sim pullout.launch.py limit_mode:=passport trials:=10    # with GUI
    ./src/force_passport_sim/scripts/run_both.sh 40                                     # fixed then passport, headless
Each trial spawns a peg whose joint friction equals the sampled removal force; the controller ramps force 1 N per 50 ms
through a first-order lag with noisy force feedback and stops at 93% of the limit. Rows go to ~/results_p2.csv.

Differences from the Python study, to state in the paper: Gazebo friction is constant (no break-away drop, no tilt,
no wiggle action), so only the ramp controller is run. It tests the limit logic on a physics engine, not the learned policy.
