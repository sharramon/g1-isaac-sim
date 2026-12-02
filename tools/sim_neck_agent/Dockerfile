# ROS 2 Humble + aiortc in one Python, for sim_neck_agent (and neck_server when this PC is the hub;
# iproute2 lets neck_server find its own address).
# aiortc is pinned to neck_server's version (G1_teleoperation_desktop, branch neck).
FROM osrf/ros:humble-desktop
RUN apt-get update && apt-get install -y --no-install-recommends python3-pip iproute2 && rm -rf /var/lib/apt/lists/* \
 && pip3 install --no-cache-dir "aiortc==1.15.0" "aiohttp>=3.9" "numpy<2"
