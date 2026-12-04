# Gazebo Harmonic (gz-sim 8) + gz python bindings + the dock_server Python stack.
#
#   docker build -t screw-bot/gz -f sim_gz/docker/Dockerfile sim_gz/docker
#   sim_gz/docker/run.sh                  # headless mission run
#   sim_gz/docker/run.sh --gui            # with the Gazebo GUI (X11)
#
# BASE may be any image that already has `gz sim` 8 + python3-gz-transport13;
# on plain ubuntu:24.04 Gazebo Harmonic is installed from packages.osrfoundation.org.
ARG BASE=ubuntu:24.04
FROM ${BASE}
ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
RUN if ! command -v gz >/dev/null 2>&1; then \
      apt-get update && apt-get install -y --no-install-recommends curl gnupg lsb-release ca-certificates && \
      curl -fsSL https://packages.osrfoundation.org/gazebo.gpg -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg && \
      echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
        > /etc/apt/sources.list.d/gazebo-stable.list && \
      apt-get update && apt-get install -y --no-install-recommends gz-harmonic python3-gz-transport13 python3-gz-msgs10 ; \
    fi && \
    apt-get update && apt-get install -y --no-install-recommends \
      python3-numpy python3-scipy python3-yaml python3-shapely python3-websockets python3-pytest \
      libegl1 libgl1-mesa-dri mesa-utils && \
    rm -rf /var/lib/apt/lists/*
# Semantic Mapping Engine core is mounted at run time and put on PYTHONPATH (pure Python + numpy).
ENV PYTHONPATH=/work/screw-bot:/work/sme/src
WORKDIR /work/screw-bot
