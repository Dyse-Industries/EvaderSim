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

# Editable installs. /src and /ws/src hold the image's copy; compose mounts the host trees there.
COPY evader-py /src/evader-py
COPY evadersim-py /src/evadersim-py
COPY ros/src/evader_guidance /ws/src/evader_guidance
COPY ros/src/evader_estimation /ws/src/evader_estimation
COPY ros/src/evader_perception /ws/src/evader_perception
COPY ros/src/evader_operator /ws/src/evader_operator
COPY ros/src/evader_ros /ws/src/evader_ros
RUN chmod -R a+rX /src /ws/src \
       && python3 -m venv /opt/.venv \
       && /opt/.venv/bin/pip install --no-cache-dir \
       -e /src/evader-py \
       -e /src/evadersim-py \
       -e /ws/src/evader_guidance \
       -e /ws/src/evader_estimation \
       -e /ws/src/evader_perception \
       -e /ws/src/evader_operator \
       -e /ws/src/evader_ros

ENV VIRTUAL_ENV=/opt/.venv \
       PATH="/opt/.venv/bin:${PATH}" \
       PYTHONUNBUFFERED=1

FROM analysis AS tex

ARG DEBIAN_FRONTEND=noninteractive

RUN apt-get update \
       && apt-get install -y --no-install-recommends \
       latexmk \
       lmodern \
       pandoc \
       texlive-fonts-recommended \
       texlive-latex-extra \
       texlive-plain-generic \
       texlive-xetex \
       texlive-publishers \
       && rm -rf /var/lib/apt/lists/*

RUN /opt/.venv/bin/pip install --no-cache-dir -e '/src/evader-py[analysis]'
COPY evader-py/docker/overrides.json /opt/.venv/share/jupyter/lab/settings/overrides.json
RUN chmod -R a+rX /opt/.venv/share/jupyter/lab/settings
ENTRYPOINT []
