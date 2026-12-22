# Starshaped roadmap navigation (ICRA 2025): headless Gazebo evaluation in the two bundled worlds.
#
# Build:       docker build -t starshaped_roadmap .
# Quick demo:  docker run --rm starshaped_roadmap
#              (the released node with its own start and goal in the Maze world, about 1 minute)
# Random start/goal pairs, layout of Table I (see docker/evaluate.py for the methods):
#              docker run --rm -v "$PWD/results:/results" -e SR_RESULTS=/results starshaped_roadmap \
#                  --trials 30 --methods ours,foa_rm,foa
#              (the mounted folder must be writable by uid 1000; several hours)
#
# star_ros.py is not modified: docker/star_ros_eval.patch makes a copy, star_ros_eval.py, that takes
# the start, goal and controller from the environment and writes the result of the run.
FROM ros:noetic-ros-base-focal

ENV DEBIAN_FRONTEND=noninteractive

# The image's ROS apt source (snapshots.ros.org) answers 403: use packages.ros.org and the current key.
RUN rm -f /etc/apt/sources.list.d/ros1-snapshots.list \
    && apt-get update && apt-get install -y --no-install-recommends curl ca-certificates \
    && curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
       -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu focal main" \
       > /etc/apt/sources.list.d/ros1-latest.list \
    && apt-get update && apt-get install -y --no-install-recommends \
        patch python3-pip \
        ros-noetic-gazebo-ros ros-noetic-gazebo-plugins ros-noetic-xacro \
        ros-noetic-robot-state-publisher ros-noetic-tf \
        ros-noetic-turtlebot3-description ros-noetic-jsk-recognition-msgs \
    && rm -rf /var/lib/apt/lists/*

# requirements.txt has no versions and lacks scikit-learn and networkx
RUN pip3 install --no-cache-dir numpy==1.23.5 scipy==1.10.1 matplotlib==3.6.3 shapely==1.8.5.post1 \
        scikit-learn==1.2.2 networkx==2.8.8

COPY . /ws/src/starshaped_roadmap
RUN cd /ws/src/starshaped_roadmap \
    && patch --binary -o ss_rm/star_ros_eval.py ss_rm/star_ros.py docker/star_ros_eval.patch \
    && chmod 644 ss_rm/star_ros_eval.py \
    && cp docker/headless.launch env/launch/headless.launch \
    && . /opt/ros/noetic/setup.sh && cd /ws && catkin_make -j3

RUN useradd -m -u 1000 demo && printf '#!/bin/bash\nset -e\nsource /ws/devel/setup.bash\nexec "$@"\n' > /entry.sh \
    && chmod 755 /entry.sh
ENV PYTHONUNBUFFERED=1 PYTHONDONTWRITEBYTECODE=1
USER demo
ENTRYPOINT ["/entry.sh", "python3", "/ws/src/starshaped_roadmap/docker/evaluate.py"]
CMD []
