FROM ubuntu:24.04

ENV DEBIAN_FRONTEND=noninteractive

COPY --from=ghcr.io/astral-sh/uv:0.11.17 /uv /uvx /bin/


RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    python3 \
    python3-venv \
    python3-pip \
    git \
    curl \
    ca-certificates \
    libgl1 \
    libglib2.0-0 \
    libgomp1 \
    libsm6 \
    libxext6 \
    libxrender1 \
    xvfb \
    apt-utils \
    sudo \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /app
WORKDIR /app/src

RUN useradd -m -s /bin/bash devuser && \
    echo "devuser ALL=(ALL) NOPASSWD:ALL" >> /etc/sudoers && \
    chown -R devuser:devuser /app

USER devuser
ENV USER=devuser
ENV HOME=/home/devuser
ENV LOGNAME=devuser

# Keep the same release as the 3DS SITL image.
ARG ARDUPILOT_REF=Copter-4.7.2
RUN git clone --depth 1 --branch "${ARDUPILOT_REF}" --recurse-submodules \
    --shallow-submodules https://github.com/ArduPilot/ardupilot.git ardupilot && \
    cd ardupilot && \
    git log -1 --format='ArduPilot %H (%ci) %s' > /app/ardupilot_version.txt && \
    Tools/environment_install/install-prereqs-ubuntu.sh -y

WORKDIR /app/src/ardupilot
RUN bash -lc 'source /home/devuser/venv-ardupilot/bin/activate && \
    ./waf configure --board sitl && \
    ./waf copter -j2'

WORKDIR /app

EXPOSE 5762/tcp


USER root
COPY --chown=devuser:devuser . /app/
RUN install -d -o devuser -g devuser /app/logs && \
    chmod +x /app/docker/entrypoint.sh

USER devuser
# PyBullet publishes an x86-64 Linux wheel for Python 3.11.
RUN uv sync --python 3.11 --locked --group viewer

ENTRYPOINT ["/app/docker/entrypoint.sh"]
