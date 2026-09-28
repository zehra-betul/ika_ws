FROM osrf/ros:humble-desktop-full

RUN apt-get update && apt-get install -y \
    ros-humble-gazebo-ros-pkgs \
    ros-humble-joint-state-publisher-gui \
    ros-humble-xacro \
    ros-humble-image-transport-plugins \
    ros-humble-navigation2 \
    ros-humble-nav2-bringup \
    ros-humble-slam-toolbox \
    ros-humble-ros2-control \
    ros-humble-ros2-controllers \
    ros-humble-gazebo-ros2-control \
    ros-humble-twist-mux \
    ros-humble-rqt \
    ros-humble-rqt-common-plugins \
    ros-humble-tf2-tools \
    ros-humble-tf2-ros \
    ros-humble-rviz2 \
    ros-humble-robot-localization \
    ros-humble-topic-tools \
    ros-humble-ros2bag \
    ros-humble-rosbag2-storage-default-plugins \
    ros-humble-rmw-cyclonedds-cpp \
    libeigen3-dev \
    ros-humble-pcl-ros \
    ros-humble-pcl-conversions \
    ros-humble-visualization-msgs \
    git \
    cmake \
    build-essential \
    nano \
    htop \
    wget \
    curl \
    && rm -rf /var/lib/apt/lists/*

RUN apt-get update && apt-get install -y \
    ros-humble-pointcloud-to-laserscan \
    && rm -rf /var/lib/apt/lists/*

RUN mkdir -p /root/.gazebo/models && \
    git clone --depth 1 https://github.com/osrf/gazebo_models /root/.gazebo/models

# Point-LIO — livox bağımlılığı opsiyonel yapılıyor
RUN mkdir -p /point_lio_ws/src && \
    cd /point_lio_ws/src && \
    git clone https://github.com/dfloreaa/point_lio_ros2.git && \
    cd point_lio_ros2 && \
    sed -i 's/find_package(livox_ros_driver2 REQUIRED)/find_package(livox_ros_driver2 QUIET)/' CMakeLists.txt && \
    sed -i 's/find_package(livox_interfaces REQUIRED)/find_package(livox_interfaces QUIET)/' CMakeLists.txt && \
    sed -i 's/bool pcd_save_en = false/bool pcd_save_en = true/' src/laserMapping.cpp && \
    cd /point_lio_ws && \
    bash -c "source /opt/ros/humble/setup.bash && \
             colcon build --symlink-install"

# Cartographer SLAM kurulumu (Odometrisiz SLAM için en iyi alternatif)
RUN apt-get update && apt-get install -y \
    ros-humble-cartographer \
    ros-humble-cartographer-ros \
    && rm -rf /var/lib/apt/lists/*

ENV NVIDIA_VISIBLE_DEVICES=all
ENV NVIDIA_DRIVER_CAPABILITIES=all,graphics,utility,compute
ENV QT_X11_NO_MITSHM=1
ENV GAZEBO_MODEL_PATH=$GAZEBO_MODEL_PATH:/work/src/ika/models

WORKDIR /work

RUN echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc && \
    echo "source /point_lio_ws/install/setup.bash" >> ~/.bashrc && \
    echo "source /work/install/setup.bash" >> ~/.bashrc

RUN apt-get update && apt-get install -y \
    ros-humble-nav2-mppi-controller \
    && rm -rf /var/lib/apt/lists/*

RUN apt-get update && apt-get install -y \
    ros-humble-librealsense2* \
    && rm -rf /var/lib/apt/lists/*

RUN apt-get update && apt-get install -y \
    python3-pip \
    && pip3 install --no-deps mediapipe==0.10.9 \
    && pip3 install "numpy==1.26.4" "protobuf==3.20.3" absl-py flatbuffers sounddevice \
    && rm -rf /var/lib/apt/lists/*
