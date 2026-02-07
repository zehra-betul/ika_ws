FROM osrf/ros:humble-desktop-full

RUN apt-get update && apt-get install -y \
    ros-humble-gazebo-ros-pkgs \
    ros-humble-joint-state-publisher-gui \
    ros-humble-xacro \
    && rm -rf /var/lib/apt/lists/*

ENV NVIDIA_VISIBLE_DEVICES=all
ENV NVIDIA_DRIVER_CAPABILITIES=all,graphics,utility,compute
ENV GAZEBO_MODEL_DATABASE_URI=""
ENV QT_X11_NO_MITSHM=1
ENV GAZEBO_MODEL_PATH=$GAZEBO_MODEL_PATH:/work/src/ika/models

WORKDIR /work

RUN echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
RUN echo "source /work/install/setup.bash" >> ~/.bashrc