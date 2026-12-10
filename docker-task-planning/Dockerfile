FROM ros:humble-ros-base-jammy

WORKDIR /ros2_ws
COPY ros2_ws/src/ ./src/
RUN . /opt/ros/humble/setup.sh && colcon build

COPY sort_objects.py ./
CMD ["bash", "-c", "source /ros2_ws/install/setup.bash && exec python3 -u /ros2_ws/sort_objects.py"]
