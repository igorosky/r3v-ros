# syntax=docker/dockerfile:1
#
# Image the experiments run in, built by experiments/run.sh. It holds the
# toolchains and dependencies only: run.sh mounts the repository and
# scripts/in_container.sh builds it there, so code changes need no new image.
# The build context is the two package.xml files and this file.

ARG BASE_IMAGE=ros:humble-ros-base
FROM ${BASE_IMAGE}
ARG ROS_DISTRO=humble
ARG RUST_TOOLCHAIN=stable
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ENV DEBIAN_FRONTEND=noninteractive \
    ROS_DISTRO=${ROS_DISTRO} \
    RUSTUP_HOME=/opt/rust/rustup \
    PATH=/opt/rust/cargo/bin:${PATH} \
    XDG_RUNTIME_DIR=/tmp/runtime-root \
    NVIDIA_VISIBLE_DEVICES=all \
    NVIDIA_DRIVER_CAPABILITIES=all

# Vulkan loader and Mesa (Intel, lavapipe); on the Jetson the NVIDIA driver and
# its ICD come from the host through the nvidia container runtime.
RUN apt-get update \
 && apt-get install -y --no-install-recommends \
      build-essential ca-certificates cmake curl ffmpeg git liboctomap-dev procps \
      python3-colcon-common-extensions python3-numpy python3-rosdep rsync unzip zstd \
      libegl1 libvulkan1 mesa-vulkan-drivers vulkan-tools \
      "ros-${ROS_DISTRO}-geometry-msgs" \
      "ros-${ROS_DISTRO}-image-transport-plugins" \
      "ros-${ROS_DISTRO}-nav-msgs" \
      "ros-${ROS_DISTRO}-rmw-cyclonedds-cpp" \
      "ros-${ROS_DISTRO}-rosbag2" \
      "ros-${ROS_DISTRO}-rosbag2-compression-zstd" \
      "ros-${ROS_DISTRO}-rosbag2-storage-mcap" \
      "ros-${ROS_DISTRO}-sensor-msgs-py" \
      "ros-${ROS_DISTRO}-tf2-ros-py" \
      "ros-${ROS_DISTRO}-xacro" \
 && rm -rf /var/lib/apt/lists/*

# Ubuntu's rustc is too old for the r3v crates (edition 2024). CARGO_HOME is
# set per run (the cache volume), the toolchain stays here.
RUN curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs \
    | CARGO_HOME=/opt/rust/cargo sh -s -- -y --no-modify-path --profile minimal \
        --default-toolchain "${RUST_TOOLCHAIN}"

# Build, run and test dependencies of r3v_ros (lint included).
COPY r3v_interfaces/package.xml /tmp/r3v-ros/r3v_interfaces/package.xml
COPY r3v_ros/package.xml /tmp/r3v-ros/r3v_ros/package.xml
RUN apt-get update \
 && (rosdep init 2>/dev/null || true) \
 && rosdep update --rosdistro "${ROS_DISTRO}" \
 && rosdep install --from-paths /tmp/r3v-ros --ignore-src -y --rosdistro "${ROS_DISTRO}" \
 && rm -rf /var/lib/apt/lists/* /tmp/r3v-ros

# wgpu probes EGL/Wayland too, which wants a runtime dir.
RUN mkdir -m 0700 -p "${XDG_RUNTIME_DIR}"
