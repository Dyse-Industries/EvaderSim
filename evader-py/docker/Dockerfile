# evader:py — the `evader` command, the notebook stage, and the shared Python packages.
# No Gazebo, no ROS DDS. Build context is the repository root.
FROM ubuntu:24.04 AS analysis

ARG DEBIAN_FRONTEND=noninteractive

RUN apt-get update \
 && apt-get install -y --no-install-recommends \
        ca-certificates \
        python3 \
        python3-pip \
        python3-venv \
 && rm -rf /var/lib/apt/lists/*

COPY evader-py /tmp/evader-py
COPY sim/evadersim-py /tmp/evadersim-py
COPY ros/src/evader_guidance /tmp/evader_guidance
COPY ros/src/evader_estimation /tmp/evader_estimation
COPY ros/src/evader_perception /tmp/evader_perception
COPY ros/src/evader_operator /tmp/evader_operator
COPY ros/src/evader_interfaces /tmp/evader_interfaces
RUN python3 -m venv /opt/.venv \
 && /opt/.venv/bin/pip install --no-cache-dir \
      "/tmp/evader-py[analyze]" \
      /tmp/evadersim-py \
      /tmp/evader_guidance \
      /tmp/evader_estimation \
      /tmp/evader_perception \
      /tmp/evader_operator \
      /tmp/evader_interfaces \
 && rm -rf /tmp/evader-py /tmp/evadersim-py /tmp/evader_guidance /tmp/evader_estimation \
      /tmp/evader_perception /tmp/evader_operator /tmp/evader_interfaces

ENV VIRTUAL_ENV=/opt/.venv \
    PATH="/opt/.venv/bin:${PATH}" \
    PYTHONUNBUFFERED=1

ENTRYPOINT ["evader"]

FROM analysis AS notebook
RUN /opt/.venv/bin/pip install --no-cache-dir "notebook==7.6.6" "ipykernel==7.4.0"
ENTRYPOINT []
