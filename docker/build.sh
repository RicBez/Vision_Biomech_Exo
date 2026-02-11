#!/bin/bash

docker buildx build -f ./ultralytics-ROS_melodic.Dockerfile -t yolov8/ros/biomech:melodic \
    --build-arg USER_ID=$(id -u) \
    --build-arg GROUP_ID=$(id -g) .
