#!/usr/bin/env bash

echo "Building and source project..."

cd ~/ros2_ws && colcon build --packages-select attach_shelf && source install/setup.bash

echo "Launching..."

# ros2 launch attach_shelf pre_approach.launch.xml obstacle:=0.5 degrees:=-90
ros2 launch attach_shelf attach_to_shelf.launch.py obstacle:=0.5 degrees:=-90 final_approach:=true

