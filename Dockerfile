FROM ros:lyrical

# Install pyserial (via apt — most reliable in ROS images)
RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-serial \
    && rm -rf /var/lib/apt/lists/*

# Optional: add user to dialout so serial works without privilege
RUN usermod -aG dialout ubuntu   

WORKDIR /ros2_ws

# Source ROS 2 automatically in every interactive shell
RUN echo "source /opt/ros/lyrical/setup.bash" >> /root/.bashrc

CMD ["bash"]
