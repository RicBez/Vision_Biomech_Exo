FROM ultralytics/ultralytics:latest

USER root

ARG USER_ID
ARG GROUP_ID

ENV USERNAME=biomech

# Set the environment to noninteractive (no user input)
ENV DEBIAN_FRONTEND noninteractive

RUN apt-get update &&\
    DEBIAN_FRONTEND=noninteractive TZ=Etc/UTC apt-get -y install tzdata

# Setup timezone
RUN apt-get update && \
    DEBIAN_FRONTEND=noninteractive apt-get install -y locales locales-all

# Upgrade all existing packages
RUN set -x \
        && apt-get update \
        && apt-get upgrade -y

#################
## Create user ##
#################

# Add some packages we need later on
RUN apt-get update \
        && apt-get install -y sudo apt-transport-https ca-certificates git vim htop curl wget mesa-utils \
        && apt-get install -y software-properties-common libnss3 dirmngr gnupg2 lsb-release tmux apt-utils \
        && rm -rf /var/lib/apt/lists/*

RUN apt-get update && apt-get upgrade -y && \
    apt-get install --fix-broken

# Add user
# Create new user `${USERNAME}` and disable password and gecos for later --gecos explained well here: https://askubuntu.com/a/1195288/635348
RUN addgroup --gid $GROUP_ID ${USERNAME}
RUN adduser --disabled-password --gecos '' --uid $USER_ID --gid $GROUP_ID ${USERNAME}
# RUN usermod -a -G sudo ${USERNAME}
#  Add new user docker to sudo group
RUN adduser ${USERNAME} sudo
# Ensure sudo group users are not asked for a password when using sudo command by ammending sudoers file
RUN echo '%sudo ALL=(ALL) NOPASSWD:ALL' >> /etc/sudoers

USER ${USERNAME}
WORKDIR /home/${USERNAME}

#########################
## Install ROS melodic ##
#########################

# setup sources.list
RUN sudo sh -c 'echo "deb http://packages.ros.org/ros/ubuntu $(lsb_release -sc) main" > /etc/apt/sources.list.d/ros-latest.list'
# setup keys
RUN sudo apt-key adv --keyserver hkp://keyserver.ubuntu.com:80 --recv-keys C1CF6E31E6BADE8868B172B4F42ED6FBAB17C654

# setup environment
ENV LANG C.UTF-8
ENV LC_ALL C.UTF-8

# install ros packages
RUN sudo apt-get update && sudo apt-get install -y ros-melodic-desktop-full

# Environment setup
RUN echo "source /opt/ros/melodic/setup.bash" >> .bashrc

# Dependencies for building packages
RUN sudo apt-get install -y python3-catkin-pkg python3-rosdep python3-rosinstall python3-rosinstall-generator python3-wstool build-essential

RUN sudo apt-get install python3-rosdep && \
    sudo rosdep init && \
    rosdep update

RUN sudo apt-get install -y ros-melodic-catkin python-catkin-tools

#RUN mkdir -p catkin_ws/src && \
#    cd catkin_ws/src && \
#    . ~/.bashrc && \
#    catkin_init_workspace && \
#    cd .. && catkin_make && \
#    echo "source /opt/ros/melodic/setup.bash" >> ~/.bashrc

# Set python3

RUN sudo apt-get install -y python3-pip \
        python3-all-dev \
        python3-rospkg \
        python-catkin-tools \
        python3-dev \
        python3-numpy \
        python3-pip \
        python3-yaml

RUN pip3 install rospkg catkin_pkg netifaces

RUN DEBIAN_FRONTEND=noninteractive sudo apt-get install -y ros-melodic-desktop-full --fix-missing

ENV ROS_PYTHON_VERSION 3

# Install packages, after cleaning the docker
RUN sudo apt-get update && \
    sudo apt-get install -y \
        vim \
        nano \
        gedit \
        tmux \
        terminator \
        usbutils

RUN . /opt/ros/melodic/setup.sh && \
    mkdir -p ~/catkin_ws/src && \
    cd ~/catkin_ws/src && \
    catkin_init_workspace && \
    cd .. && catkin_make && \
    echo "source ~/catkin_ws/devel/setup.bash" >> ~/.bashrc

# TODO if you want to install REalsense library: https://github.com/IntelRealSense/librealsense/blob/master/scripts/Docker/Dockerfile

# Install librealsense SDK
#RUN mkdir ~/git && cd git/ && \
#    git clone https://github.com/Microsoft/vcpkg.git && \
#    cd vcpkg/ && \
#    sudo apt-get update && sudo apt-get install -y unzip libudev-dev && \
#    ./bootstrap-vcpkg.sh && \
#    ./vcpkg integrate install && \
#    ./vcpkg install realsense2

# Install ros nodes for melodic
#RUN cd ~/catkin_ws/src/ && \
#    git clone https://github.com/IntelRealSense/realsense-ros.git && \
#    cd realsense-ros/ && \
#    git checkout `git tag | sort -V | grep -P "^2.\d+\.\d+" | tail -1` && \
#    cd ../../ && \
#    sudo apt-get install -y ros-melodic-ddynamic-reconfigure ros-melodic-librealsense* && \
#    . /opt/ros/melodic/setup.sh && \
#    catkin_make clean && \
#    catkin_make -DCATKIN_ENABLE_TESTING=False -DCMAKE_BUILD_TYPE=Release && \
#    catkin_make install


# Install dependencies for bar code
RUN pip3 install opencv-python opencv-contrib-python

# Install python package for realsense
# RUN pip3 install pyrealsense2

# clean docker image
RUN sudo apt-get clean -y && \
	sudo apt-get autoremove --purge -y && \
	sudo rm -rf /var/lib/apt/lists/* && \
	sudo rm -rf /tmp/*

COPY ./tmux.conf /home/${USERNAME}/.tmux.conf

COPY ./entrypoint.sh /
RUN sudo chmod +x /entrypoint.sh
ENTRYPOINT [ "/entrypoint.sh" ]
