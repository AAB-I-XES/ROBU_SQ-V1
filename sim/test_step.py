#!/usr/bin/env python3
"""Single step: drive up it with and without jumping.   python sim/test_step.py"""
import math
import mujoco
import numpy as np

import scene
from lqr_control import Robot, DRIVE
from terrain import CourseSpec

m, d, courses, ids = scene.build(1, CourseSpec(n_steps=1, top_len=4.0))
c, r = courses[0], ids[0]
bot = Robot(m, d, r)
hit = set(r.base_geoms) | set(r.leg_geoms)
edge = c.x0 + c.u_up


def trial(rise, v, dist, seed):
    rng = np.random.default_rng(seed)
    c.set_params(step_rise=rise, mu_slip=1.0, rough_amp=0.0, rough_seed=0); c.apply(m)
    scene.reset_robot(m, d, r, c, h=0.385, yaw=rng.uniform(-0.03, 0.03))
    d.qpos[r.qpos_root] = edge - 1.5 + rng.uniform(-0.05, 0.05)
    bot.reset(); mujoco.mj_forward(m, d)
    jumped = dist is None
    for _ in range(int(5.0 / m.opt.timestep)):
        if not jumped and d.qpos[r.qpos_root] >= edge - dist:
            bot.jump(); jumped = True
        bot.step(v)
        mujoco.mj_step(m, d)
        if d.xmat[r.base][8] < math.cos(0.8) or any((x.geom1 in hit) != (x.geom2 in hit) for x in d.contact[:d.ncon]):
            return False
    return d.qpos[r.qpos_root] > edge + 0.2 and bot.mode == DRIVE


for rise in (0.02, 0.04, 0.06, 0.08):
    for v in (0.5, 0.8):
        drive = sum(trial(rise, v, None, s) for s in range(20))
        dist = max((0.15, 0.22, 0.29, 0.36, 0.43), key=lambda x: sum(trial(rise, v, x, s) for s in range(100, 108)))  # tune
        jump = sum(trial(rise, v, dist, s) for s in range(20))                                                      # test
        print(f"step {rise * 100:.0f} cm at {v} m/s: drive only {drive}/20 | jump {dist} m before edge {jump}/20", flush=True)
