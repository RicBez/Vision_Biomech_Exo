#!/bin/bash                                                                 

# Source ROS and workspaces
if [ -f /opt/ros/melodic/setup.bash ]
then
    source /opt/ros/melodic/setup.bash
fi

sudo chown biomech:root /dev/video0

sudo chown -R biomech:biomech /usr/src/ultralytics

# cd /home/biomech && sudo chown -R biomech:root *

cd ~/catkin_ws && catkin_make && cd ..
source ~/catkin_ws/devel/setup.bash

echo -e "\033[0;36mWelcome to ROS-Melodic with Yolov8 container!\033[0m"

bash

# Execute the command passed into this entrypoint
exec "$@"