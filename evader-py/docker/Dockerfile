# evader-py analysis image: the `evader` command and the [analyze] extras.
# No Gazebo, no ROS DDS. Build context is evader-py/. Packages come from
# pyproject.toml, so the pins live in one place.
# Compose mounts the live checkout at /opt/evader-py; PYTHONPATH puts its src first.
FROM ubuntu:24.04 AS analysis

ARG DEBIAN_FRONTEND=noninteractive

RUN apt-get update \
 && apt-get install -y --no-install-recommends \
        ca-certificates \
        python3 \
        python3-pip \
        python3-venv \
 && rm -rf /var/lib/apt/lists/*

COPY pyproject.toml /tmp/evader-py/pyproject.toml
COPY src /tmp/evader-py/src
RUN python3 -m venv /opt/venv \
 && /opt/venv/bin/pip install --no-cache-dir "/tmp/evader-py[analyze]" \
 && rm -rf /tmp/evader-py

ENV VIRTUAL_ENV=/opt/venv \
    PATH="/opt/venv/bin:${PATH}" \
    PYTHONPATH=/opt/evader-py/src \
    PYTHONUNBUFFERED=1

ENTRYPOINT ["evader"]

FROM analysis AS notebook
RUN /opt/venv/bin/pip install --no-cache-dir "notebook==7.6.6" "ipykernel==7.4.0"
ENTRYPOINT []