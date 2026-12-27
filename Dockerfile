# NORM-Nav (ICRA 2026): headless simulation demo on ROS 2 Humble / Gazebo Classic 11 (CPU only)
#
# Build (from the repository root):
#   docker build -t osrr/ei-nav__norm-nav:demo .
# Run (15 to 25 minutes; no GPU, no display, no LLM key):
#   docker run --rm --cpus=3 --memory=24g -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=36 osrr/ei-nav__norm-nav:demo
#
# FIXES=1 (-e FIXES=1) runs only the constrained trials with docker/extra_trials.patch applied to a copy of the files.
#
# What is replaced (see docker/run_demo.py):
#   - the LLM parser: the structured constraint is published by hand on /behavioral_constraints
#   - GroundingDINO + SAM 2: object masks are projected from the simulator (docker/Dockerfile.perception runs the real one)
#   - the Gazebo model bundle on Baidu: the public osrf/gazebo_models; text_model1..3 (house number signs) are missing
FROM ros:humble-ros-base-jammy

ARG FAST_LIO_COMMIT=151615cd08c7c6c1ae803ea13ac487a387efeeb7
ARG GAZEBO_MODELS_COMMIT=8163eb4b5e7e21985c6591d1c0bfb56468c0093f

RUN apt-get update && apt-get install -y --no-install-recommends \
      git ca-certificates xvfb libgl1-mesa-dri \
      ros-humble-gazebo-ros-pkgs ros-humble-gazebo-dev \
      ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-nav2-mppi-controller \
      ros-humble-nav2-rotation-shim-controller ros-humble-nav2-smac-planner \
      ros-humble-pcl-ros ros-humble-pcl-conversions ros-humble-cv-bridge \
      ros-humble-joint-state-publisher ros-humble-robot-state-publisher ros-humble-xacro \
      ros-humble-rviz2 ros-humble-rviz-common ros-humble-rviz-default-plugins ros-humble-rviz-rendering \
      ros-humble-tf2-sensor-msgs ros-humble-tf2-geometry-msgs ros-humble-tf-transformations \
      ros-humble-message-filters ros-humble-rmw-fastrtps-cpp ros-humble-sensor-msgs-py \
      libpcl-dev libeigen3-dev libapr1-dev libboost-all-dev libprotobuf-dev qtbase5-dev \
      python3-numpy python3-scipy python3-sklearn python3-opencv python3-matplotlib \
    && rm -rf /var/lib/apt/lists/*

# Public Gazebo models used by the three worlds
RUN git clone --filter=blob:none --no-checkout https://github.com/osrf/gazebo_models.git /opt/gazebo_models \
    && cd /opt/gazebo_models \
    && git sparse-checkout set ambulance apartment asphalt_plane cardboard_box dumpster fast_food fire_hydrant gas_station hatchback hatchback_blue hatchback_red house_1 house_2 house_3 lamp_post law_office oak_tree osrf_first_office pickup pine_tree postbox post_office radio_tower salon stop_light stop_light_post stop_sign suv telephone_pole thrift_shop truss_bridge  \
    && git checkout -q ${GAZEBO_MODELS_COMMIT} && rm -rf .git

WORKDIR /ws
COPY src src
# Submodule (a plain clone leaves the folder empty)
RUN if [ ! -f src/localization/FAST_LIO/package.xml ]; then \
      rm -rf src/localization/FAST_LIO \
      && git clone -b ROS2 https://github.com/KEEPSLAMDUNK/FAST_LIO.git src/localization/FAST_LIO \
      && git -C src/localization/FAST_LIO checkout -q ${FAST_LIO_COMMIT} \
      && git -C src/localization/FAST_LIO submodule update --init --recursive; fi

# Livox SDK 2 (the copy bundled with the driver)
RUN cmake -S src/sensors/livox_ros_driver2/Livox-SDK2 -B /tmp/sdk -DCMAKE_BUILD_TYPE=Release \
    && cmake --build /tmp/sdk -j2 && cmake --install /tmp/sdk && ldconfig && rm -rf /tmp/sdk

RUN . /opt/ros/humble/setup.sh && MAKEFLAGS=-j2 colcon build --parallel-workers 1 \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF

COPY docker /ws/docker
RUN useradd -m -u 1000 demo && mkdir -p /out && chown demo /out
USER demo
ENV RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOCALHOST_ONLY=1 OUT_DIR=/out
ENTRYPOINT ["/ws/docker/entrypoint.sh"]
CMD ["python3", "/ws/docker/run_demo.py"]
