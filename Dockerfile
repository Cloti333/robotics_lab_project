#ROS 2 Humble, Gazebo Fortress, Nav2, slam_toolbox and ros2_control: all that this project needs
FROM osrf/ros:humble-desktop

ENV DEBIAN_FRONTEND=noninteractive

#Uncomment the following line if you get the "release file is not valid yet" error during apt-get
#   (solution from: https://stackoverflow.com/questions/63526272/release-file-is-not-valid-yet-docker)
#RUN echo "Acquire::Check-Valid-Until \"false\";\nAcquire::Check-Date \"false\";" | cat > /etc/apt/apt.conf.d/10no--check-valid-until

#Install tools required to configure the Gazebo repository
RUN apt-get update \
    && apt-get install -y -o Acquire::Retries=3 \
        ca-certificates \
        curl \
        gnupg \
        lsb-release \
        sudo \
    && rm -rf /var/lib/apt/lists/*

#Install Gazebo Ignition and ROS 2 packages before building the workspace.
#Keep update and install together so package-list caching cannot separate them.
RUN curl -fsSL --retry 3 https://packages.osrfoundation.org/gazebo.gpg \
        --output /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" > /etc/apt/sources.list.d/gazebo-stable.list \
    && apt-get update \
    && apt-get install -y -o Acquire::Retries=3 \
        ignition-fortress \
        ros-humble-xacro \
        ros-humble-rviz2 \
        ros-humble-turtle-tf2-py \
        ros-humble-tf2-ros \
        ros-humble-tf2-tools \
        ros-humble-turtlesim \
        ros-humble-plotjuggler-ros \
        ros-humble-urdf-tutorial \
        ros-humble-ros-ign-bridge \
        ros-humble-ros-gz \
        ros-humble-controller-manager \
        ros-humble-ros2-control \
        ros-humble-ros2-controllers \
        ros-humble-ign-ros2-control \
        ros-humble-joint-state-publisher \
        ros-humble-joint-state-publisher-gui \
        ros-humble-moveit \
        ros-humble-moveit-ros-planning-interface \
        ros-humble-moveit-configs-utils \
        ros-humble-usb-cam \
        ros-humble-camera-calibration \
        ros-humble-slam-toolbox \
        ros-humble-nav2-amcl \
        ros-humble-rqt-tf-tree \
        ros-humble-navigation2 \
        ros-humble-nav2-bringup \
    && rm -rf /var/lib/apt/lists/*

#Environment variables
ENV DISPLAY=:0
ENV HOME=/home/user
ENV ROS_DISTRO=humble

#Non root user with your own UID and GID, so that the files of the mounted folder stay yours:
#   docker build -t rl_image --build-arg USER_ID=$(id -u) --build-arg GROUP_ID=$(id -g) .
ARG USER_ID=1000
ARG GROUP_ID=1000
RUN addgroup --gid $GROUP_ID user \
    && adduser --disabled-password --gecos '' --uid $USER_ID --gid $GROUP_ID user \
    && echo "user:user" | chpasswd \
    && echo "user ALL=(ALL:ALL) ALL" >> /etc/sudoers
USER user

#The repository is not copied: it is mounted on src when the container starts (see README.md)
RUN mkdir -p ${HOME}/ros2_ws/src
WORKDIR ${HOME}/ros2_ws

#In every terminal: ROS 2, and the workspace once it is built
RUN echo "source /opt/ros/humble/setup.bash" >> ${HOME}/.bashrc \
    && echo "[ -f ~/ros2_ws/install/setup.bash ] && source ~/ros2_ws/install/setup.bash" >> ${HOME}/.bashrc \
    && echo "source /usr/share/colcon_argcomplete/hook/colcon-argcomplete.bash" >> ${HOME}/.bashrc
