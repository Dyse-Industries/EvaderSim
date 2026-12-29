# evader:py — the `evader` command, the notebook stage, and the shared Python packages.
# No Gazebo, no ROS DDS. Build context is the repository root.
FROM ubuntu:24.04 AS analysis

ARG DEBIAN_FRONTEND=noninteractive

ENV PIP_BREAK_SYSTEM_PACKAGES=1 \
    PIP_DISABLE_PIP_VERSION_CHECK=1 \
    PYTHONUNBUFFERED=1

RUN apt-get update \
       && apt-get install -y --no-install-recommends \
       ca-certificates \
       python3 \
       python3-pip \
       && rm -rf /var/lib/apt/lists/*

# Editable installs. /src and /ws/src hold the image's copy; compose mounts the host trees there.
COPY evader-py /src/evader-py
COPY evadersim-py /src/evadersim-py
COPY ros/src/evader_description /ws/src/evader_description
COPY ros/src/evader_guidance /ws/src/evader_guidance
COPY ros/src/evader_estimation /ws/src/evader_estimation
COPY ros/src/evader_perception /ws/src/evader_perception
COPY ros/src/evader_operator /ws/src/evader_operator
COPY ros/src/evader_ros /ws/src/evader_ros
RUN chmod -R a+rX /src /ws/src \
       && pip install --no-cache-dir \
        -e /src/evader-py \
        -e /src/evadersim-py \
        -e /ws/src/evader_description \
        -e /ws/src/evader_guidance \
        -e /ws/src/evader_estimation \
        -e /ws/src/evader_perception \
        -e /ws/src/evader_operator \
        -e /ws/src/evader_ros

FROM analysis AS tex

ARG DEBIAN_FRONTEND=noninteractive

ENV JUPYTER_CONFIG_DIR=/usr/local/etc/jupyter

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

RUN pip install --no-cache-dir -e '/src/evader-py[analysis]'

# jupyter branding setup
RUN pip install --no-cache-dir jupyterlab-branding-extension
RUN touch /usr/local/etc/jupyter/migrated && chmod -R a+rX /usr/local/etc/jupyter /usr/local/share/jupyter/



ENTRYPOINT []
