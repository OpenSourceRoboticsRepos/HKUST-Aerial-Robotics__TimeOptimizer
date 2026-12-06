# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

TimeOptimizer (Gao, Wu, Pan, Zhou, Shen, IROS 2018, "Optimal Time Allocation for Quadrotor Trajectory Generation") re-times an arbitrary piecewise-polynomial spatial trajectory p(s) so that it is traversed in minimum time under per-axis velocity / acceleration (and jerk-like) limits. The time mapping s -> t is optimised through b(s) = (ds/dt)^2, a(s) = d^2s/dt^2 on a grid of step `d_s`; the minimum-time objective sum 2 d_s / (sqrt(b_k)+sqrt(b_k+1)) is written as a second-order cone program (SOCP) and solved with MOSEK 8.1 (licensed).

ROS 1 catkin workspace layout (tested upstream on Ubuntu 16.04 / Kinetic):

```
time_optimizer/            catkin package (the method + demo)
  src/time_optimizer.cpp   MinimumTimeOptimizer::MinimumTimeGeneration(): builds and solves the SOCP via the MOSEK C API
  src/timeAllocator.h      Allocator: result (a, b, s, time grids per segment)
  src/trajectory_base.h    abstract Trajectory (getVel/getAcc wrt s) - implement for other curve types
  src/traj_poly_mono.h     monomial-polynomial implementation used by the demo
  src/trajectory_generator_waypoint.cpp  minimum-jerk/snap waypoint QP (closed form, Eigen) for the spatial curve
  src/demo.cpp             node: waypoints (traj.json or /waypoints topic) -> spatial traj -> time optimisation
                           -> publishes pos/vel/acc commands at 100 Hz; dumps pos/vel/acc/time.txt into pkg_path
  launch/clean_demo.launch file-based demo (+RViz); inte_demo.launch interactive (needs utils/ packages)
  traj.json                5 demo waypoints; draw.py (Python 2) plots the dumped commands
  third_party/             bundled MOSEK 8.1 header + binaries (need ~/mosek/mosek.lic)
utils/rviz_plugins, utils/waypoint_generator   RViz 3D-goal tool + waypoint publisher (interactive demo only)
```

Key parameters (launch `planning/*`): `d_s` grid step in s, `max_vel`, `max_acc`, `max_d_acc` (bounds the change of acceleration between grid cells: `max_d_acc*d_s`), `rho` (weight of the sum-of-squared a_k regulariser; 0 = pure minimum time), `dev_order` (4 = min-snap spatial curve).

## Build / run (native, upstream)

```bash
cd ~/catkin_ws/src && git clone https://github.com/HKUST-Aerial-Robotics/TimeOptimizer.git && cd .. && catkin_make
roslaunch time_optimizer clean_demo.launch      # needs a MOSEK licence in ~/mosek
```

## Docker (replication, no MOSEK licence)

`Dockerfile` (root, `ros:noetic-ros-base-focal`) builds only the `time_optimizer` package. The bundled MOSEK header/libs are
replaced *inside the image* by `docker/mosek_shim/` (`mosek.h` + `mosek_shim.cpp` -> `libmosek64.so`): an implementation of
the MOSEK C-API subset used by `time_optimizer.cpp` that records bounds, rows, QUAD/RQUAD cones and the objective and solves the
identical problem with Clarabel 0.11.1 (C API from Clarabel.cpp, Rust build; RQUAD cones are mapped exactly to standard SOCs).
`-e MOSEK_SHIM_SOLVER=ecos` selects ECOS 2.0.10 instead, but ECOS stalls on the demo problem (MAXIT, gap 8e-4, although its primal
point is within 7e-8 of the optimum) so the demo then reports "temporal optimization fail". Upstream sources compile unchanged.
The shim prints solver status/iterations and the primal residuals on the original MOSEK-form problem, and dumps the standard-form
SOCP when `TIMEOPT_SOCP_DUMP=<file>` is set.

```bash
docker build --progress=plain -t osrr/hkust-aerial-robotics__timeoptimizer:demo .
docker run --rm --name osrr_timeopt -e ROS_MASTER_PORT=11499 osrr/hkust-aerial-robotics__timeoptimizer:demo
```

`docker/run_demo.sh` (default CMD): runs `docker/headless_demo.launch` (= clean_demo.launch without RViz), waits until all
commands are published, then `docker/verify_socp.py` (re-solves the dumped SOCP with Clarabel and SCS, compares objectives and
residuals) and `docker/check_demo.py` (per-axis |v|, |a| limits, waypoints passed, duration == SOCP optimum, faster than the
heuristic allocation), and prints `[demo] RESULT: PASS|FAIL`. Env: `TRAJ_JSON`, `MAX_VEL`, `MAX_ACC`, `D_S`, `OUT_DIR`.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/hkust-aerial-robotics__timeoptimizer:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/hkust-aerial-robotics__timeoptimizer:demo osrr/hkust-aerial-robotics__timeoptimizer:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
