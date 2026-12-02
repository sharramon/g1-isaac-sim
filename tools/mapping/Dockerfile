# nvblox (Isaac ROS 3.2) baked into NVIDIA's Isaac ROS dev image, so it survives restarts.
# The base image is built once by isaac_ros_common's run_dev.sh (release-3.2): see docs/MAPPING_SETUP.md.
FROM isaac_ros_dev-x86_64
RUN apt-get update && apt-get install -y --no-install-recommends ros-humble-isaac-ros-nvblox \
 && rm -rf /var/lib/apt/lists/*
