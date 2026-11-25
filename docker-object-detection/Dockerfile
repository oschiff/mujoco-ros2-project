FROM ros:humble-ros-base-jammy

ENV TZ=Europe/Berlin


RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-humble-cv-bridge \
        python3-opencv \
        python3-numpy \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ros2_ws
COPY ros2_ws/src/ /ros2_ws/src/

RUN . /opt/ros/humble/setup.sh && colcon build


CMD ["bash", "-c", "source /ros2_ws/install/setup.bash && ros2 run object_detection detection_node"]
