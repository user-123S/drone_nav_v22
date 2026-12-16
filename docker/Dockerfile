FROM osrf/ros:humble-desktop

ENV DEBIAN_FRONTEND=noninteractive \
    GZ_VERSION=harmonic \
    WS=/root/ardu_ws \
    LANG=C.UTF-8 \
    LC_ALL=C.UTF-8

SHELL ["/bin/bash", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends \
        wget curl git lsb-release gnupg default-jre \
        python3-pip python3-vcstool python3-colcon-common-extensions \
        python3-pytest python3-numpy python3-matplotlib python3-pexpect python3-future \
    && rm -rf /var/lib/apt/lists/*

RUN wget -q https://packages.osrfoundation.org/gazebo.gpg \
        -O /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
        > /etc/apt/sources.list.d/gazebo-stable.list \
    && wget -q https://raw.githubusercontent.com/osrf/osrf-rosdep/master/gz/00-gazebo.list \
        -O /etc/ros/rosdep/sources.list.d/00-gazebo.list

RUN mkdir -p $WS/src && cd $WS \
    && vcs import --recursive --input https://raw.githubusercontent.com/ArduPilot/ardupilot/master/Tools/ros2/ros2.repos src \
    && vcs import --recursive --input https://raw.githubusercontent.com/ArduPilot/ardupilot_gz/main/ros2_gz.repos src \
    && git clone --depth 1 https://github.com/ArduPilot/ardupilot_ros.git src/ardupilot_ros

RUN apt-get update && rosdep update \
    && cd $WS && source /opt/ros/humble/setup.bash \
    && rosdep install --from-paths src --ignore-src -r -y --skip-keys gazebo-ros-pkgs \
    && rm -rf /var/lib/apt/lists/*

RUN cd $WS && git clone --recurse-submodules --branch v4.7.0 \
        https://github.com/ardupilot/Micro-XRCE-DDS-Gen.git \
    && cd Micro-XRCE-DDS-Gen && ./gradlew assemble
ENV PATH="${PATH}:/root/ardu_ws/Micro-XRCE-DDS-Gen/scripts"

RUN pip3 install --no-cache-dir MAVProxy pymavlink "empy==3.3.4"

RUN cd $WS && source /opt/ros/humble/setup.bash \
    && MAKEFLAGS=-j2 colcon build --parallel-workers 1 --packages-up-to ardupilot_ros ardupilot_gz_bringup \
       --cmake-args -DBUILD_TESTING=OFF \
    && rm -rf build log

COPY src/drone_nav $WS/src/drone_nav
RUN cd $WS && source /opt/ros/humble/setup.bash && source install/setup.bash \
    && colcon build --packages-select drone_nav --symlink-install

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh \
    && echo "source /opt/ros/humble/setup.bash" >> /root/.bashrc \
    && echo "source $WS/install/setup.bash" >> /root/.bashrc \
    && echo "cd $WS" >> /root/.bashrc

WORKDIR /root/ardu_ws
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
