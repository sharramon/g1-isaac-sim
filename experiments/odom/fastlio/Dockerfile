# FAST-LIO2 (ROS 2 branch) + KISS-ICP on ROS Humble, for offline odometry tests on sim bags.
FROM osrf/ros:humble-desktop
RUN apt-get update && apt-get install -y --no-install-recommends \
      git cmake build-essential libpcl-dev libeigen3-dev python3-pip \
      ros-humble-pcl-ros ros-humble-pcl-conversions ros-humble-rosbag2-storage-default-plugins \
 && rm -rf /var/lib/apt/lists/*
# Livox SDK2 + livox_ros_driver2: FAST-LIO2 needs its message type to build
RUN git clone --depth 1 https://github.com/Livox-SDK/Livox-SDK2.git /tmp/sdk2 \
 && cmake -S /tmp/sdk2 -B /tmp/sdk2/build && cmake --build /tmp/sdk2/build -j8 && cmake --install /tmp/sdk2/build && rm -rf /tmp/sdk2
RUN mkdir -p /ws/src && cd /ws/src \
 && git clone --depth 1 https://github.com/Livox-SDK/livox_ros_driver2.git \
 && git clone --depth 1 -b ROS2 --recursive https://github.com/hku-mars/FAST_LIO.git \
 && cp livox_ros_driver2/package_ROS2.xml livox_ros_driver2/package.xml
RUN cd /ws && . /opt/ros/humble/setup.sh \
 && colcon build --cmake-args -DROS_EDITION=ROS2 -DDISTRO_ROS=humble -DCMAKE_BUILD_TYPE=Release
RUN pip3 install --no-cache-dir "kiss-icp" "numpy<2" rosbags
