# Build and test slam_toolbox from the local checkout.
#   docker build --build-arg ROS_DISTRO=jazzy .
ARG ROS_DISTRO=rolling
FROM ros:${ROS_DISTRO}-ros-base

# RUN LINE BELOW TO REMOVE debconf ERRORS (MUST RUN BEFORE ANY apt-get CALLS)
RUN echo 'debconf debconf/frontend select Noninteractive' | debconf-set-selections

RUN apt-get update && apt-get upgrade -y && apt-get install -y --no-install-recommends apt-utils

# slam_toolbox
WORKDIR /colcon_ws
COPY . src/slam_toolbox
RUN . /opt/ros/${ROS_DISTRO}/setup.sh \
    && rosdep update --rosdistro=${ROS_DISTRO} \
    && rosdep install -y -r --from-paths src --ignore-src

RUN . /opt/ros/${ROS_DISTRO}/setup.sh \
    && colcon build  --cmake-args=-DCMAKE_BUILD_TYPE=Release \
    && colcon test \
    && colcon test-result --verbose
