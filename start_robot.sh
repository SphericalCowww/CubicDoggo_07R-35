#!/bin/bash
source /opt/ros/jazzy/setup.bash
source /home/cubicwouf/Documents/CubicDoggo_07R-35/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export QT_QPA_PLATFORM=xcb

export ROS_DOMAIN_ID=72
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET

ros2 launch so101_bringup so101_real_moveit_2devices.launch.py teleop:=true port:=/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B8E112477-if00 follower_id:=my_follower use_rviz:=false &
SO101_PID=$!
sleep 5
ros2 launch my_robot_bringup cubic_doggo.with_lifecycle.launch.py &
DOGGO_PID=$!
wait


