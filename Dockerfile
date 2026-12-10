FROM ros:humble-ros-base-jammy

ENV DEBIAN_FRONTEND=noninteractive \
    GZ_VERSION=harmonic

# 1. Системні пакети та інструменти збирання
RUN apt-get update && apt-get install -y --no-install-recommends \
    sudo git wget curl lsb-release gnupg ca-certificates \
    build-essential ccache gawk make cmake \
    python3-pip python3-dev python3-lxml python3-vcstool \
    python3-colcon-common-extensions python3-rosdep \
    libxml2-dev libxslt1-dev default-jre mesa-utils nano \
    && rm -rf /var/lib/apt/lists/*

# 2. Gazebo Harmonic
RUN wget https://packages.osrfoundation.org/gazebo.gpg -O /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg \
 && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" > /etc/apt/sources.list.d/gazebo-stable.list \
 && apt-get update && apt-get install -y gz-harmonic \
 && rm -rf /var/lib/apt/lists/*

# 3. rosdep для пари ROS 2 Humble + Gazebo Harmonic
RUN (rosdep init || true) \
 && wget https://raw.githubusercontent.com/osrf/osrf-rosdep/master/gz/00-gazebo.list -O /etc/ros/rosdep/sources.list.d/00-gazebo.list

# 4. Звичайний користувач (uid 1000, як у Ubuntu/WSL)
RUN useradd -m -u 1000 -s /bin/bash student \
 && echo "student ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/student \
 && mkdir -p /opt/ardu_ws/src && chown -R student:student /opt/ardu_ws

USER student
ENV HOME=/home/student
ENV PATH=$PATH:/home/student/.local/bin:/opt/ardu_ws/Micro-XRCE-DDS-Gen/scripts
WORKDIR /opt/ardu_ws

# 5. Python-залежності для збирання ArduPilot SITL
RUN pip3 install --user empy==3.3.4 pexpect future pyserial lxml pymavlink MAVProxy setuptools wheel

# 6. Вихідні коди ArduPilot, micro-ROS та ardupilot_gz
RUN rosdep update \
 && vcs import --recursive --input https://raw.githubusercontent.com/ArduPilot/ardupilot/master/Tools/ros2/ros2.repos src \
 && vcs import --recursive --input https://raw.githubusercontent.com/ArduPilot/ardupilot_gz/main/ros2_gz.repos src

# 7. Генератор Micro-XRCE-DDS-Gen
RUN git clone --recurse-submodules --branch v4.7.0 https://github.com/ardupilot/Micro-XRCE-DDS-Gen.git \
 && cd Micro-XRCE-DDS-Gen && ./gradlew assemble

# 8. Залежності ROS
RUN . /opt/ros/humble/setup.sh \
 && sudo apt-get update \
 && rosdep install --from-paths src --ignore-src -r -y \
 && sudo rm -rf /var/lib/apt/lists/*

# 9. Збирання (2 потоки, щоб вистачило пам'яті)
RUN . /opt/ros/humble/setup.sh \
 && MAKEFLAGS=-j2 colcon build --parallel-workers 2 --packages-up-to ardupilot_gz_bringup ardupilot_msgs

RUN echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc \
 && echo "source /opt/ardu_ws/install/setup.bash" >> ~/.bashrc \
 && echo "export GZ_VERSION=harmonic" >> ~/.bashrc

WORKDIR /home/student
CMD ["/bin/bash"]
