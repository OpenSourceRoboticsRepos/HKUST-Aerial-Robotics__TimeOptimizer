---
venue: IROS
year: 2018
repo: HKUST-Aerial-Robotics__TimeOptimizer
url: https://github.com/HKUST-Aerial-Robotics/TimeOptimizer
commit: 40b2377
paper: Optimal Time Allocation for Quadrotor Trajectory Generation
languages: C++ (ROS 1 catkin), Python 2 plot script
ros: "ROS 1 Noetic (upstream: Kinetic)"
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/run_demo.sh, docker/headless_demo.launch, docker/check_demo.py, docker/verify_socp.py, docker/mosek_shim/mosek.h, docker/mosek_shim/mosek_shim.cpp
base_image: ros:noetic-ros-base-focal
gpu_required: "no"
data: bundled (time_optimizer/traj.json, 5 waypoints)
demo: "paper's clean_demo headless: min-snap spatial trajectory through traj.json waypoints, SOCP re-timing (MOSEK replaced by Clarabel through a MOSEK-C-API shim), 100 Hz pos/vel/acc commands dumped and checked against limits; SOCP cross-checked with Clarabel-py, ECOS, SCS"
run_command: docker build --progress=plain -t osrr/hkust-aerial-robotics__timeoptimizer:demo . && docker run --rm --name osrr_timeopt -e ROS_MASTER_PORT=11499 osrr/hkust-aerial-robotics__timeoptimizer:demo
result: success
result_detail: "traj.json (vmax 4, amax 3): Clarabel OPTIMAL in 22 iters, optimal time 16.817 s (heuristic 17.1 s), max |v| 4.000, max |a| 3.000 per axis, waypoints hit <2 cm; ECOS/Clarabel-py agree to 6.5e-8; [demo] RESULT: PASS"
fixes: "MOSEK (licensed) replaced in-image by a MOSEK-C-API shim (mosek.h + libmosek64.so) solving the same SOCP with Clarabel 0.11.1 (ECOS 2.0.10 tried first: stalls at MAXIT); built only time_optimizer package on Noetic with -std=c++14 (PCL 1.10); headless launch without RViz; numpy/scipy pinned for scs/ecos wheels"
image_size: 4.7 GB
build_minutes: 5
work_minutes: 35
date: "2026-12-06"
---

## Summary

TimeOptimizer re-times a piecewise-polynomial quadrotor trajectory to be as fast as possible under per-axis velocity/acceleration limits, by optimising b(s) = (ds/dt)^2 over a grid in the curve parameter and solving the resulting second-order cone program (SOCP). Upstream solves it with MOSEK 8.1, which needs a licence. No licence was requested or used: in the Docker image only, the bundled `mosek.h` and `libmosek64.so` are replaced by a small shim that implements the MOSEK C-API subset the code calls. The shim passes the identical conic problem to the open-source interior-point solver **Clarabel 0.11.1**. The upstream `time_optimizer.cpp` and `demo.cpp` compile unchanged. The paper's file-based demo (`clean_demo.launch`, minus RViz) runs headless on CPU. It produces a re-timed trajectory whose duration equals the SOCP optimum, saturates exactly at v_max = 4 m/s and a_max = 3 m/s^2 per axis without exceeding them, and passes all waypoints. Independent solvers agree on the optimum. Result: **success**.

## Repository

- `time_optimizer/` catkin package: `src/time_optimizer.cpp` (builds the SOCP through the MOSEK C API: variables a, b, c, d and slacks, QUAD and RQUAD cones), `src/demo.cpp` (node: waypoints -> min-snap spatial trajectory -> time optimisation -> 100 Hz commands, dumps pos/vel/acc/time.txt), `traj.json`, `launch/clean_demo.launch` and `inte_demo.launch`, `third_party/` (MOSEK 8.1 header and binaries).
- `utils/rviz_plugins`, `utils/waypoint_generator`: interactive RViz tools. Not built, because they need a display.
- No Dockerfile, no tests.

## Steps

1. Read README, CMakeLists, `time_optimizer.cpp` and `demo.cpp`. The MOSEK calls used are: makeenv/maketask, putvarbound, putconbound, putarow, appendcone (QUAD, RQUAD), putclist, putobjsense, optimizetrm, getsolsta, getxx, getprimalobj, plus a few cosmetic calls. The objective (rho = 0) is 2·d_s·Σ d_k, with d_k·(c_k + c_{k+1}) ≥ 1 (RQUAD with fixed t = √2) and c_k ≤ √b_k (QUAD). This is exactly the paper's minimum-time SOCP. There is also an RQUAD regulariser cone on the a_k variables.
2. Wrote `docker/mosek_shim/`. It is a minimal `mosek.h` plus `mosek_shim.cpp`, built as `libmosek64.so`. It records the task and converts it to standard conic form using only exact reformulations:
   - FX bounds become equalities.
   - LO/UP/RA bounds become non-negative-orthant rows.
   - QUAD cones become SOCs.
   - Each RQUAD cone 2x0x1 ≥ ‖x2..‖², x0, x1 ≥ 0 becomes the SOC ((x0+x1)/√2, (x0−x1)/√2, x2..), which is the same set.

   After solving, the shim prints the primal residuals evaluated on the **original MOSEK-form** bounds, rows and cones. When `TIMEOPT_SOCP_DUMP` is set, it dumps the standard-form problem.
3. First backend: ECOS 2.0.10 (C). The image built, but ECOS hit MAXIT on the demo SOCP: `exitflag=-1 iters=200 ... primal obj=16.816536192 gap=8.44e-04`. The demo then printed `temporal optimization fail`. (A first version also dumped the problem after ECOS had equilibrated it in place, which gave a bogus cross-check. Fixed by serialising before `ECOS_setup`.) ECOS's primal point is in fact feasible and within 6.5e-8 of the optimum, but ECOS cannot certify it; the regulariser cone makes the problem badly conditioned.
4. Switched the default backend to **Clarabel** (Clarabel.cpp v0.11.1 C API, built with Rust 1.83 via cargo, linked statically into the shim). ECOS is still available with `-e MOSEK_SHIM_SOLVER=ecos`. Clarabel reports `status=OPTIMAL iters=22 time≈25-38 ms ... gap=6.57e-09 pres=2.75e-13`, and the residuals on the original MOSEK-form problem are 0 / 8.9e-16 / 0.
5. Build: `ros:noetic-ros-base-focal`, with apt packages PCL, Eigen, tf, nav_msgs and visualization_msgs. Only `time_optimizer` is copied into `/ws/src`. In the image copy, `third_party/include/mosek.h` is replaced by the shim header and `third_party/lib/mosek8_1/libmosek64.so` is a link to the shim. Built with `catkin_make -j3 -DCMAKE_CXX_FLAGS=-std=c++14`, because PCL 1.10 headers need C++14 and the later flag overrides the package's `-std=c++11`.
6. Python cross-check (`docker/verify_socp.py`): re-solves the dumped SOCP with Clarabel-py 0.9.0, ECOS-py 2.0.14 and SCS 3.2.4. The pip `scs` wheel needed numpy ≥ 1.24 (C-API 0x10), so numpy 1.24.4 and scipy 1.10.1 are pinned. SCS with its default normalisation diverged (objective −11.4), so it runs with `normalize=False`. A solver's objective counts towards agreement only if its solution is feasible to 1e-6.
7. Demo script `docker/run_demo.sh`:
   - Starts the ROS master on `$ROS_MASTER_PORT` (11499 used here) and runs `docker/headless_demo.launch`, which is clean_demo.launch without RViz, same parameters.
   - Waits until the node has finished publishing the commands, then stops it.
   - Runs `verify_socp.py` and `check_demo.py`. The latter checks per-axis |v| ≤ v_max and |a| ≤ a_max (2 % tolerance), that every waypoint is passed within 0.1 m, the end position, that the duration equals the SOCP objective (±0.05 s), and that the re-timed trajectory is faster than the demo's heuristic allocation.
   - Prints `[demo] RESULT: PASS|FAIL`.

## Result

Default run (host load average ≈ 8.1–8.7 on 16 cores, from `uptime`; container wall time 32 s, mostly real-time command playback):

```
[TimeOptimizer DEMO] Temporal trajectory generated
[mosek-shim] Clarabel 0.11.1: status=OPTIMAL (flag 1) iters=22 time=38.1 ms | MOSEK task: vars=1561 rows=2418 cones=347 -> standard form n=1561 eq=1042 lin=3271 soc=347 | primal obj=16.816537285 gap=6.57e-09 pres=2.75e-13 dres=5.23e-19
[mosek-shim] residuals on original MOSEK-form problem: var-bound 0.00e+00, con-bound 8.88e-16, cone 0.00e+00
[TimeOptimizer DEMO] time cunsume in temporal trajectory is: 0.0513862
[verify] ECOS 2.0.14: exitFlag=-2 (Run into numerical problems) iters=298 primal-dual gap=8.4e-04
[verify] shim solution (used by demo)   obj=16.816537285  rel.diff=0.00e+00  res: eq=8.9e-16 lin=0.0e+00 soc=0.0e+00
[verify] Clarabel 0.9.0                 obj=16.816537285  rel.diff=3.16e-11  res: eq=2.1e-15 lin=0.0e+00 soc=5.4e-12
[verify] ECOS 2.0.14                    obj=16.816536192  rel.diff=6.50e-08  res: eq=1.7e-12 lin=2.0e-08 soc=3.1e-08
[verify] SCS 3.2.4                      obj=16.816533808  rel.diff=2.07e-07  res: eq=5.9e-10 lin=5.9e-05 soc=6.4e-07  (not converged to 1e-6 feasibility: ignored)
[verify] max relative objective difference of the feasible (res<=1e-6) solutions to the demo's solution: 6.50e-08 -> AGREE
[demo] samples=1682 (100 Hz)  trajectory duration (last command) = 16.81 s ; SOCP objective (optimal time) = 16.817 s ; heuristic allocation before re-timing = 17.1 s
[demo] max |vel| per axis x,y,z = [4.    3.609 0.   ]  (limit 4.0)
[demo] max |acc| per axis x,y,z = [3.    1.789 0.   ]  (limit 3.0)
[demo] min distance of commanded path to each waypoint = [0.    0.015 0.016 0.019 0.   ]
[demo] trajectory checks: all ok
[demo] RESULT: PASS
```

Second test with my own 3-D waypoints, v_max = 2 and a_max = 1.5: Clarabel OPTIMAL in 19 iterations, optimal time 13.578 s against a heuristic of 15.7 s. Velocity and acceleration saturate at exactly 2.0 and 1.5 on x and y. ECOS-py returns "close to optimal" and agrees to 7.9e-9. Result: PASS.

**How it was checked that the substitute solves the same SOCP as MOSEK:**
- The problem is built by the unchanged upstream code through the same API calls.
- The shim's conversion uses only exact reformulations (step 2).
- The returned point satisfies the original MOSEK-form bounds, rows and cones to ≤ 1e-15.
- Clarabel certifies optimality (duality gap 6.6e-9).
- Two independent solvers agree on the optimum to 3e-11 (Clarabel-py) and 6.5e-8 (ECOS-py).
- The duration of the actually published trajectory (sum of 2·d_s/(√b_k + √b_{k+1})) equals the SOCP objective, so the conic relaxation is tight as the paper argues.
- The result shows the paper's qualitative behaviour (README GIF and paper figures): the re-timed motion rides the velocity and acceleration limits on the dominant axis and never exceeds them.

No numeric table from the paper was reproduced.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/HKUST-Aerial-Robotics__TimeOptimizer.git
cd HKUST-Aerial-Robotics__TimeOptimizer
docker build --progress=plain -t osrr/hkust-aerial-robotics__timeoptimizer:demo .
docker run --rm --name osrr_timeopt -e ROS_MASTER_PORT=11499 osrr/hkust-aerial-robotics__timeoptimizer:demo
# own waypoints / limits, keep outputs (time/pos/vel/acc.txt, socp.txt, demo.log):
docker run --rm --name osrr_timeopt -e ROS_MASTER_PORT=11499 -v $PWD/my.json:/my.json -e TRAJ_JSON=/my.json \
  -e MAX_VEL=2 -e MAX_ACC=1.5 -v $PWD/out:/tmp/timeopt_out osrr/hkust-aerial-robotics__timeoptimizer:demo
# ECOS backend instead of Clarabel (fails on the default demo, see Steps 3):
docker run --rm -e MOSEK_SHIM_SOLVER=ecos osrr/hkust-aerial-robotics__timeoptimizer:demo
```

Build logs are in `/data/ecervera/replication_scratch/HKUST-Aerial-Robotics__TimeOptimizer/` (`build*.log`, `run_final.log`, `run_wp2.log`, `run_ecos.log`).

## Limitations / notes

- MOSEK itself was not run (no licence), so the solver timings (Clarabel ≈ 25–38 ms, total temporal optimisation ≈ 33–51 ms under host load ≈ 8) are not comparable with the paper's MOSEK timings.
- ECOS, the first open-source substitute, does not converge to a certified optimum on this problem: it hits MAXIT with gap 8e-4, although its primal point is optimal to 6.5e-8. Clarabel is used by default for that reason. SCS (first-order) does not reach 1e-6 feasibility within 1e5 iterations and is reported only for information.
- The interactive RViz demo (`inte_demo.launch`, `rviz_plugins`, `waypoint_generator`) and `draw.py` (Python 2, matplotlib GUI) were not run. The dumped `pos/vel/acc/time.txt` files are the same data `draw.py` plots.
- Ported from Kinetic to Noetic. The only change needed was the C++14 flag, passed on the command line. `time_optimizer.cpp` has an extra `min_T` constraint bound that is pushed but never used upstream (the `assert` is compiled out in Release); the shim reproduces the upstream behaviour.
- Image is 4.7 GB, mostly PCL dev packages, the Rust toolchain and build artefacts. It could be slimmed with a multi-stage build.
- CPU only. The GPU was not needed.
