FROM ros:humble-ros-base-jammy

RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-pytest ros-humble-ament-copyright ros-humble-ament-flake8 ros-humble-ament-pep257 \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ros2_ws
COPY ros2_ws/src/ ./src/
RUN . /opt/ros/humble/setup.sh && colcon build

ENV PYTHONUNBUFFERED=1
CMD ["bash", "-c", "source /ros2_ws/install/setup.bash && exec ros2 run task_planning planning_node"]
