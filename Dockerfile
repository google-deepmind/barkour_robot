# Barkour robot (IROS 2024, "The Design of the Barkour Benchmark for Robot Agility"):
# headless, hardware-free build and test of the host-side EtherCAT motor-control stack
# (actuator/ethercat_host) with Bazel 7.1.2, as documented in docs/motor_control.md.
#
# Build (from the repository root, max. 3 parallel jobs):
#   docker build --progress=plain -t barkour:demo .
# Run the demo (unit tests + 1 kHz control loop on the fake EtherCAT host, prints
# "[demo] RESULT: PASS|FAIL"):
#   docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void \
#     --name barkour barkour:demo
# Options (environment variables): DEMO_SECONDS [5] (duration of the fake-host control loop).
#
# The EtherLab user-space library (stable-1.5, pinned commit) is cloned into
# actuator/ethercat_host/etherlab and configured without kernel modules, only to
# generate config.h (no EtherCAT hardware or kernel module is needed for the demo).
FROM ubuntu:22.04

ARG DEBIAN_FRONTEND=noninteractive
ARG BAZELISK_VERSION=v1.20.0
ARG ETHERLAB_COMMIT=b46bf55bbb341891680300e66d43844132d340c1

RUN apt-get update && apt-get install -y --no-install-recommends \
        autoconf automake build-essential ca-certificates curl git libtool \
        pkg-config python3 python3-venv unzip zip \
    && rm -rf /var/lib/apt/lists/*

RUN curl -fsSL -o /usr/local/bin/bazel \
        "https://github.com/bazelbuild/bazelisk/releases/download/${BAZELISK_VERSION}/bazelisk-linux-amd64" \
    && chmod 0755 /usr/local/bin/bazel

RUN useradd -m -s /bin/bash barkour
USER barkour
ENV USE_BAZEL_VERSION=7.1.2 \
    MAKEFLAGS=-j3
WORKDIR /home/barkour/barkour_robot
COPY --chown=barkour:barkour actuator/ actuator/

# EtherLab user-space library: only config.h is generated, no kernel module is built.
WORKDIR /home/barkour/barkour_robot/actuator/ethercat_host
RUN git clone https://gitlab.com/etherlab.org/ethercat.git etherlab \
    && git -C etherlab checkout ${ETHERLAB_COMMIT} \
    && cd etherlab && ./bootstrap \
    && ./configure --disable-kernel --disable-8139too --enable-generic

WORKDIR /home/barkour/barkour_robot/actuator
RUN bazel build --jobs=3 --cxxopt='-std=c++17' -c opt //ethercat_host:all \
    && bazel test --jobs=3 --local_test_jobs=3 --cxxopt='-std=c++17' -c opt //ethercat_host:all \
    && bazel shutdown

COPY --chown=barkour:barkour docker/run_demo.sh /home/barkour/barkour_robot/docker/
CMD ["bash", "/home/barkour/barkour_robot/docker/run_demo.sh"]
