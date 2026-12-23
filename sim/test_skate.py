#!/usr/bin/env python3
"""Skating stride on flat ground: straight, turns, reverse, stop.   python sim/test_skate.py [--view] [--jumps]"""
import argparse, math, time
import mujoco
import numpy as np

import scene
from lqr_control import Robot, DRIVE

# (start time [s], speed [m/s], turn rate [rad/s])
SCRIPT = [(0, 0.0, 0.0), (1, 0.6, 0.0), (6, 0.6, 1.0), (10, 0.6, -1.0), (14, 0.8, 0.0), (18, -0.4, 0.0), (21, 0.0, 0.0)]
JUMPS = (3.3, 15.0)       # only with --jumps: jumping out of a skating run can still fall

ap = argparse.ArgumentParser(description=__doc__); ap.add_argument("--view", action="store_true"); ap.add_argument("--jumps", action="store_true")
a = ap.parse_args()
m, d, courses, ids = scene.build(1)
c, r = courses[0], ids[0]
c.set_params(step_rise=0.0, mu_slip=1.0, rough_amp=0.0, rough_seed=0); c.apply(m)
for g in range(m.ngeom):                       # one big flat floor, so turns do not leave the lane
    if m.geom(g).name == "abyss":
        m.geom_pos[g][2] = 0.0
floor_robot = Robot(m, d, r, skate=True)
links = scene.LinkAnimator(m, d, r)
scene.reset_robot(m, d, r, c, h=0.385)
mujoco.mj_forward(m, d)
vw = None
if a.view:
    from mujoco import viewer as mjv
    vw = mjv.launch_passive(m, d)
    vw.cam.distance, vw.cam.elevation = 2.5, -15
tilt = stride = 0.0
err, fell, wall0 = [], False, time.perf_counter()
for i in range(int(24.0 / m.opt.timestep)):
    t = i * m.opt.timestep
    _, v, w = [s for s in SCRIPT if s[0] <= t][-1]
    if any(j <= t < j + m.opt.timestep for j in (JUMPS if a.jumps else ())):
        floor_robot.jump()
    floor_robot.step(v, w_cmd=w)
    mujoco.mj_step(m, d)
    R = d.xmat[r.base]
    tilt = max(tilt, math.degrees(math.acos(np.clip(R[8], -1, 1))))
    stride = max(stride, abs(floor_robot.amp))
    fell |= R[8] < math.cos(0.8)
    if 3.0 < t < 18.0 and floor_robot.mode == DRIVE:
        fwd = np.array([R[0], R[3]]) / math.hypot(R[0], R[3])
        err.append(abs(d.qvel[r.qvel_root:r.qvel_root + 2] @ fwd - v))
    if vw and i % 8 == 0:
        links.update(); vw.cam.lookat[:] = d.xpos[r.base]; vw.sync()
        time.sleep(max(0.0, t - (time.perf_counter() - wall0)))
print(f"{'FELL' if fell else 'stayed up'} | worst tilt {tilt:.1f} deg | max stride ±{stride * 100:.1f} cm"
      f" | mean speed error {np.mean(err):.3f} m/s")
raise SystemExit(int(fell))
