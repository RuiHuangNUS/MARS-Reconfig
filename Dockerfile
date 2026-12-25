# MARS-Reconfig (ICRA 2025): controllability margins and reconfiguration sequences, headless, CPU only.
#
# Build:  docker build -t mars-reconfig:demo .
# Run:    docker run --rm mars-reconfig:demo
# Keep the plans, GIFs and logs (existing folder "results"):
#   docker run --rm --user "$(id -u):$(id -g)" -e HOME=/tmp -e OUT_DIR=/results -v "$PWD/results:/results" \
#     mars-reconfig:demo
#
# Exit code: only the working parts; add -e STRICT=1 to ask for all criteria.
# The CoppeliaSim scenes in Simulation/ are not run: the simulator is not part of this image and is not downloaded
# (see docker/sim/Dockerfile, optional).
FROM python:3.9-slim-bookworm

# Python 3.9 from the .pyc files, imageio 2.9.0 from the README, the rest from the same years.
RUN pip install --no-cache-dir \
    numpy==1.23.5 scipy==1.9.3 matplotlib==3.6.3 pillow==9.5.0 imageio==2.9.0

ENV MPLBACKEND=Agg \
    OPENBLAS_NUM_THREADS=1 \
    PYTHONDONTWRITEBYTECODE=1 \
    PYTHONUNBUFFERED=1

RUN useradd --create-home --uid 1000 mars
WORKDIR /mars
COPY Algorithm Algorithm
COPY Picture/robot_configuration_3x2.gif Picture/robot_configuration_3x3.gif \
     Picture/full_self_reconfiguration_3x2.gif Picture/full_self_reconfiguration_3x3.gif \
     Picture/partial_self_reconfiguration_3x2.gif Picture/partial_self_reconfiguration_3x3.gif Picture/
COPY docker docker

USER mars
CMD ["python3", "/mars/docker/demo/run_demo.py"]
