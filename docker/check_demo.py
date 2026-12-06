#!/usr/bin/env python3
"""Check the commands dumped by the TimeOptimizer demo (time/pos/vel/acc.txt).

usage: check_demo.py <out_dir> <traj.json> <max_vel> <max_acc> <socp_objective>
"""
import json
import math
import sys
import numpy as np

out, trajf, vmax, amax, obj = sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4]), float(sys.argv[5])
t = np.loadtxt(f"{out}/time.txt", ndmin=1)
pos = np.loadtxt(f"{out}/pos.txt", delimiter=",", ndmin=2)
vel = np.loadtxt(f"{out}/vel.txt", delimiter=",", ndmin=2)
acc = np.loadtxt(f"{out}/acc.txt", delimiter=",", ndmin=2)
n = min(len(t), len(pos), len(vel), len(acc))
t, pos, vel, acc = t[:n], pos[:n], vel[:n], acc[:n]
wp = json.load(open(trajf))
wp = np.array([wp["x"], wp["y"], wp["z"]]).T

# heuristic time allocation used by demo.cpp for the spatial (min-jerk) trajectory, before re-timing
def heuristic(D, v=vmax, a=amax, ds=0.1):
    acct = v / a; accd = a * acct ** 2 / 2
    T = 2 * math.sqrt(a * D) / a if D < 2 * accd else 2 * acct + (D - 2 * accd) / v
    return math.ceil(T / ds) * ds
T0 = sum(heuristic(np.linalg.norm(wp[k + 1] - wp[k])) for k in range(len(wp) - 1))

tol = 0.02
vmax_obs = np.abs(vel).max(axis=0)
amax_obs = np.abs(acc).max(axis=0)
wp_dist = [np.linalg.norm(pos - w, axis=1).min() for w in wp]
print(f"[demo] samples={n} (100 Hz)  trajectory duration (last command) = {t[-1]:.2f} s ;"
      f" SOCP objective (optimal time) = {obj:.3f} s ; heuristic allocation before re-timing = {T0:.1f} s")
print(f"[demo] max |vel| per axis x,y,z = {np.round(vmax_obs, 3)}  (limit {vmax})")
print(f"[demo] max |acc| per axis x,y,z = {np.round(amax_obs, 3)}  (limit {amax})")
print(f"[demo] max speed |v| = {np.linalg.norm(vel, axis=1).max():.3f} m/s ; start pos {np.round(pos[0], 3)} ; end pos {np.round(pos[-1], 3)}")
print(f"[demo] min distance of commanded path to each waypoint = {np.round(wp_dist, 3)}")
checks = {
    "velocity within limit": bool((vmax_obs <= vmax * (1 + tol)).all()),
    "acceleration within limit": bool((amax_obs <= amax * (1 + tol)).all()),
    "passes all waypoints (<0.1 m)": bool(max(wp_dist) < 0.1),
    "ends at last waypoint (<0.1 m)": bool(np.linalg.norm(pos[-1] - wp[-1]) < 0.1),
    "duration == SOCP objective (+-0.05 s)": abs(t[-1] - obj) < 0.05,
    "re-timed faster than heuristic": t[-1] < T0,
}
for k, v in checks.items():
    print(f"[demo] check {k}: {'ok' if v else 'FAIL'}")
print(f"[demo] trajectory checks: {'all ok' if all(checks.values()) else 'FAILED'}")
sys.exit(0 if all(checks.values()) else 1)
