FROM ros:humble-ros-base-jammy

WORKDIR /ros2_ws
COPY ros2_ws/src/ ./src/
RUN . /opt/ros/humble/setup.sh && colcon build

ENV PYTHONUNBUFFERED=1
CMD ["bash", "-c", "source /ros2_ws/install/setup.bash && exec ros2 run task_planning planning_node"]
