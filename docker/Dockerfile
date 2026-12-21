# Drone Sim runtime: Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic + XRCE-DDS agent
# Runs the full stack in a container so it works even on Ubuntu 26.04 hosts.
FROM osrf/ros:jazzy-desktop

ENV DEBIAN_FRONTEND=noninteractive

# --- OSRF Gazebo repo (gz-harmonic is NOT in the Ubuntu/ROS repos) ----------
RUN apt-get update && apt-get install -y --no-install-recommends \
        wget lsb-release ca-certificates gnupg \
    && wget -q https://packages.osrfoundation.org/gazebo.gpg \
        -O /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
        > /etc/apt/sources.list.d/pkgs-osrf-archive-keyring.list \
    && rm -rf /var/lib/apt/lists/*

# Gazebo Harmonic + ROS<->Gazebo bridge + build tools + PX4 deps
RUN apt-get update && apt-get install -y --no-install-recommends \
        gz-harmonic \
        ros-jazzy-ros-gz \
        ros-jazzy-ros-gz-bridge \
        ros-jazzy-geometry-msgs \
        ros-jazzy-nav-msgs \
        python3-colcon-common-extensions \
        python3-pip \
        git \
        wget \
        lsb-release \
        ca-certificates \
        vim \
    && rm -rf /var/lib/apt/lists/*

# --- Micro XRCE-DDS Agent v2.4.3 (connects PX4 <-> ROS 2) -------------------
# Rebuilt at v2.4.3 to match ROS 2 Jazzy's Fast DDS 2.14.0 pairing and PX4's
# default protocol v2 client (UXRCE_DDS_CLIENT_USE_DDS_V3 unset).
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git ca-certificates \
        ros-jazzy-rosidl-default-generators ros-jazzy-rosidl-default-runtime \
        libasio-dev libtinyxml2-dev \
    && git clone -q -b v2.4.3 --depth 1 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git \
    && cmake -S Micro-XRCE-DDS-Agent -B Micro-XRCE-DDS-Agent/build -DCMAKE_BUILD_TYPE=Release \
    && cmake --build Micro-XRCE-DDS-Agent/build -j"$(nproc)" \
    && cmake --install Micro-XRCE-DDS-Agent/build \
    && ldconfig \
    && rm -rf Micro-XRCE-DDS-Agent /var/lib/apt/lists/*

# --- PX4 build dependencies (Python) ----------------------------------------
# PX4's SITL build needs kconfiglib (menuconfig), empy, jinja2, etc.
# Snapshot of PX4-Autopilot/Tools/setup/requirements.txt kept in this context.
COPY px4-requirements.txt /tmp/px4-requirements.txt
RUN pip3 install --no-cache-dir --break-system-packages --ignore-installed -r /tmp/px4-requirements.txt \
    && pip3 install --no-cache-dir --break-system-packages torch --index-url https://download.pytorch.org/whl/cpu \
    && rm -f /tmp/px4-requirements.txt

# PX4 checks out under a host user but the container runs as root -> silence
# git "dubious ownership" so the build doesn't warn/fail on the mounted repo.
RUN git config --global --add safe.directory '*'

WORKDIR /workspace

# Source ROS 2 + mount-point for the repos (overridden by docker-compose)
CMD ["bash", "-lc", "source /opt/ros/jazzy/setup.bash && exec bash"]
