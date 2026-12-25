# The two CoppeliaSim scenes, headless, unchanged. NOT part of the default demo.
#
# CoppeliaSim Edu is free, but only for students, teachers, professors, schools and universities, and not for commercial use.
# Read the terms at https://www.coppeliarobotics.com/previousVersions first. Whoever builds this image accepts them.
# Do not publish the built image: it contains the program.
#
#   docker build -f docker/sim/Dockerfile --build-arg ACCEPT_COPPELIASIM_EDU_LICENSE=yes -t mars-sim .
#   mkdir -p out && chmod 777 out
#   docker run --rm --network none -v "$PWD/out:/out" mars-sim full      # or: partial
#
# The scenes were made with version 4.6, which the site no longer offers; 4.10 is used.
FROM ubuntu:22.04
ARG ACCEPT_COPPELIASIM_EDU_LICENSE=no
RUN [ "$ACCEPT_COPPELIASIM_EDU_LICENSE" = yes ] || { echo "Read and accept the CoppeliaSim Edu licence first (see the top of docker/sim/Dockerfile)"; exit 1; }
RUN apt-get update && apt-get install -y --no-install-recommends ca-certificates curl xz-utils xvfb xauth procps python3-numpy \
      libgl1-mesa-dri libgl1 libglu1-mesa libglib2.0-0 libdbus-1-3 libfontconfig1 libxkbcommon0 libxkbcommon-x11-0 libxi6 \
      libxrender1 libx11-xcb1 libsm6 libice6 libxslt1.1 libraw1394-11 libusb-1.0-0 \
 && rm -rf /var/lib/apt/lists/*
RUN curl -fsSL -o /tmp/c.tar.xz https://downloads.coppeliarobotics.com/previousVersions/V4_10_0_rev0/CoppeliaSim_Edu_V4_10_0_rev0_Ubuntu22_04.tar.xz \
 && echo "7449f483f7974a664b036da524e2e45aee0753f30b08580533cc482c0d3129c8  /tmp/c.tar.xz" | sha256sum -c \
 && mkdir /opt/coppeliasim && tar -xJf /tmp/c.tar.xz -C /opt/coppeliasim --strip-components=1 && rm /tmp/c.tar.xz
COPY Simulation /scenes
COPY docker/sim /opt/sim_tools
RUN useradd --create-home --uid 1000 mars
USER mars
ENTRYPOINT ["bash", "/opt/sim_tools/run_scene.sh"]
