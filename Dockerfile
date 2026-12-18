# Headless replication image for "Vitreoretinal Surgical Robotic System with Autonomous Orbital
# Manipulation using Vector-Field Inequalities" (Koyama, Marinho, Harada, ICRA 2023).
#
# The upstream example drives two KUKA LBR4+ arms in CoppeliaSim through the ZMQ remote API.
# CoppeliaSim is not included (its Edu download requires accepting licence terms); instead the
# demo runs the upstream controller loop `_main.main()` unmodified against an offline stand-in
# of DQ_CoppeliaSimInterfaceZMQ (docker/demo/offline_sim.py), and checks the paper's
# orbital-manipulation geometry/Jacobians against finite differences. CPU only.
#
# Build:
#   docker build --progress=plain -t osrr/mmmarinho__icra2023_orbitalmanipulation:demo .
# Run the demo (prints "[demo] RESULT: PASS|FAIL"):
#   docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void \
#     osrr/mmmarinho__icra2023_orbitalmanipulation:demo
# Options: -e DEMO_STEPS=3500 (control steps of 4 ms); -e DEMO_OUTPUT_DIR=/out -v "$PWD/out:/out"
# keeps the trajectory (.npz).
# With a real CoppeliaSim (>= 4.6, scene orbital_manipulation_403_rev3.ttt open, simulation
# stopped) reachable on the host, the original example is:
#   docker run --rm -it --network host osrr/mmmarinho__icra2023_orbitalmanipulation:demo \
#     marinholab_papers_icra2023_orbitalmanipulation

FROM python:3.12-slim-bookworm

ENV PIP_NO_CACHE_DIR=1 \
    PIP_DISABLE_PIP_VERSION_CHECK=1 \
    PYTHONDONTWRITEBYTECODE=1 \
    MAKEFLAGS=-j3

RUN apt-get update \
    && apt-get install -y --no-install-recommends git libzmq5 \
    && rm -rf /var/lib/apt/lists/*

# Versions of the 2025.05 package era. dqrobotics-interface-coppeliasim-zmq provides
# dqrobotics.interfaces.coppeliasim, which _main.py imports but pyproject.toml does not list;
# its compiled module links against the system libzmq.so.5 (apt libzmq5).
RUN python -m pip install \
        "numpy==2.2.6" \
        "scipy==1.15.3" \
        "quadprog==0.1.13" \
        "dqrobotics==25.4.0a24" \
        "dqrobotics-interface-coppeliasim-zmq==25.4.0a19"

COPY . /opt/icra2023_orbitalmanipulation
WORKDIR /opt/icra2023_orbitalmanipulation
RUN git config --global --add safe.directory /opt/icra2023_orbitalmanipulation \
    && python -m pip install --no-deps . \
    && python -c "import marinholab.papers.icra2023.orbital_manipulation as m; print('installed', m.__file__)"

RUN useradd --create-home demo
USER demo
WORKDIR /home/demo
CMD ["python", "/opt/icra2023_orbitalmanipulation/docker/demo/run_demo.py"]
