# TimeOptimizer (IROS 2018, "Optimal Time Allocation for Quadrotor Trajectory Generation")
# headless, CPU-only, licence-free replication image.
#
# The upstream code solves its SOCP with MOSEK 8.1 (needs a licence). In this image the bundled
# third_party/include/mosek.h + libmosek64.so are replaced by a small MOSEK-C-API shim
# (docker/mosek_shim) that passes exactly the same conic problem to the open-source interior-point solver
# Clarabel 0.11.1 (default; ECOS 2.0.10 selectable with -e MOSEK_SHIM_SOLVER=ecos).
# Upstream sources (time_optimizer.cpp, demo.cpp, ...) are compiled unchanged.
#
# Build:  docker build --progress=plain -t osrr/hkust-aerial-robotics__timeoptimizer:demo .
# Demo (paper's clean_demo: 5 waypoints from traj.json, v_max 4 m/s, a_max 3 m/s^2, no RViz;
#       prints solver/constraint checks, Clarabel+SCS cross-check and "[demo] RESULT: PASS|FAIL"):
#         docker run --rm --name osrr_timeopt -e ROS_MASTER_PORT=11499 osrr/hkust-aerial-robotics__timeoptimizer:demo
# Other waypoints / limits:
#         docker run --rm -v $PWD/my.json:/my.json -e TRAJ_JSON=/my.json -e MAX_VEL=2 -e MAX_ACC=1.5 \
#             osrr/hkust-aerial-robotics__timeoptimizer:demo
# Keep the dumped commands (time/pos/vel/acc.txt, socp.txt, demo.log):  add -v $PWD/out:/tmp/timeopt_out
# Interactive (RViz) demo is not built (rviz_plugins / waypoint_generator need a display).
FROM ros:noetic-ros-base-focal

ENV DEBIAN_FRONTEND=noninteractive PIP_NO_CACHE_DIR=1
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential git libeigen3-dev libpcl-dev \
        ros-noetic-tf ros-noetic-nav-msgs ros-noetic-visualization-msgs \
        python3-pip python3-numpy python3-scipy \
    && rm -rf /var/lib/apt/lists/*
# cross-check solvers (Python), used only by docker/verify_socp.py
RUN pip3 install "numpy==1.24.4" "scipy==1.10.1" "clarabel==0.9.0" "scs==3.2.4" "ecos==2.0.14"

# ECOS (GPLv3) open-source SOCP solver
RUN git clone --depth 1 --branch v2.0.10 https://github.com/embotech/ecos /opt/ecos \
    && make -C /opt/ecos -j3 libecos.a

# Clarabel (Apache-2.0) interior-point conic solver, C API (Clarabel.cpp v0.11.1 -> Clarabel.rs v0.11.1), built with Rust
RUN apt-get update && apt-get install -y --no-install-recommends curl ca-certificates && rm -rf /var/lib/apt/lists/* \
    && curl -sSf https://sh.rustup.rs | sh -s -- -y --profile minimal --default-toolchain 1.83.0
RUN git clone --depth 1 --branch v0.11.1 --recurse-submodules --shallow-submodules \
        https://github.com/oxfordcontrol/Clarabel.cpp /opt/clarabel_cpp \
    && cd /opt/clarabel_cpp/rust_wrapper && CARGO_BUILD_JOBS=3 /root/.cargo/bin/cargo build --release \
    && ls -la target/release/libclarabel_c.a

# MOSEK C-API shim backed by Clarabel (default) or ECOS (MOSEK_SHIM_SOLVER=ecos)
COPY docker/mosek_shim /opt/mosek_shim
RUN cd /opt/mosek_shim && g++ -O2 -fPIC -shared -std=c++14 -DLDL_LONG -DDLONG -DCTRLC=1 \
        -I. -I/opt/ecos/include -I/opt/ecos/external/SuiteSparse_config -I/opt/clarabel_cpp/include \
        mosek_shim.cpp /opt/ecos/libecos.a /opt/clarabel_cpp/rust_wrapper/target/release/libclarabel_c.a \
        -lpthread -ldl -lm -o libmosek64.so \
    && cp libmosek64.so /usr/local/lib/ && ldconfig

# catkin workspace with the time_optimizer package only; swap the bundled MOSEK for the shim (image copy only)
COPY time_optimizer /ws/src/time_optimizer
RUN cd /ws/src/time_optimizer/third_party \
    && rm -rf lib/mosek8_1/* include/mosek.h \
    && cp /opt/mosek_shim/mosek.h include/mosek.h \
    && ln -s /usr/local/lib/libmosek64.so lib/mosek8_1/libmosek64.so
RUN . /opt/ros/noetic/setup.sh && cd /ws \
    && catkin_make -j3 -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS="-std=c++14"

COPY docker /docker
CMD ["/docker/run_demo.sh"]
