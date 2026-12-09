# Simulasi Robot Line Follower - ROS 2 Humble + Gazebo Fortress
FROM osrf/ros:humble-desktop-full

ENV DEBIAN_FRONTEND=noninteractive \
    ROS_DISTRO=humble \
    ROS_DOMAIN_ID=30

# ros_gz (Fortress), cv_bridge, xacro, rqt_image_view sudah ada di desktop-full.
# Tambahan: teleop keyboard + opencv python.
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-humble-ros-gz \
        ros-humble-teleop-twist-keyboard \
        python3-opencv \
        python3-numpy \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /root/ws
COPY ws/src ./src
RUN . /opt/ros/humble/setup.sh && colcon build --symlink-install

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh \
    && echo 'source /opt/ros/humble/setup.bash' >> /root/.bashrc \
    && echo 'source /root/ws/install/setup.bash' >> /root/.bashrc

ENTRYPOINT ["/entrypoint.sh"]
CMD ["ros2", "launch", "line_follower_sim", "sim.launch.py"]
