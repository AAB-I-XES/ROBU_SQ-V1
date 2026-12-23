#!/usr/bin/env python3
"""Repeated jump trials on flat ground.   python sim/test_jump.py [--view]"""
import argparse, math, time
import mujoco
import numpy as np

import scene
from lqr_control import Robot, DRIVE

ap = argparse.ArgumentParser(); ap.add_argument("--view", action="store_true"); ap.add_argument("--skate", action="store_true"); ap.add_argument("--trials", type=int, default=40)
a = ap.parse_args()
m, d, courses, ids = scene.build(1)
c, r = courses[0], ids[0]
c.set_params(step_rise=0.0, mu_slip=1.0, rough_amp=0.0, rough_seed=0); c.apply(m)
bot = Robot(m, d, r, skate=a.skate)
links = scene.LinkAnimator(m, d, r)
body = {r.base, *[m.geom_bodyid[g] for g in r.leg_geoms]}
hit_geoms = set(r.base_geoms) | set(r.leg_geoms)
mass0, inertia0 = m.body_mass[r.base], m.body_inertia[r.base].copy()


def trial(v, rng, viewer=None):
    k = rng.uniform(0.9, 1.15)
    m.body_mass[r.base], m.body_inertia[r.base] = mass0 * k, inertia0 * k
    scene.reset_robot(m, d, r, c, h=0.385, yaw=rng.uniform(-0.05, 0.05))
    bot.reset(); mujoco.mj_forward(m, d)
    t_jump = rng.uniform(1.5, 2.0)
    air = clear = tilt = 0.0
    failed = False
    wall0 = time.perf_counter()
    for i in range(int(5.0 / m.opt.timestep)):
        t = i * m.opt.timestep
        if t_jump <= t < t_jump + m.opt.timestep:
            bot.jump()
        bot.step(v)
        mujoco.mj_step(m, d)
        tilt = max(tilt, math.acos(np.clip(d.xmat[r.base][8], -1, 1)))
        if t > t_jump:
            z = min(d.xpos[w, 2] for w in bot.wheels) - scene.WHEEL_R - c.height(d.qpos[r.qpos_root], d.qpos[r.qpos_root + 1])
            clear = max(clear, z)
            air += m.opt.timestep * (not bot.grounded())
        for con in d.contact[:d.ncon]:
            if (con.geom1 in hit_geoms) != (con.geom2 in hit_geoms):
                failed = True
        if viewer and i % 8 == 0:                                   # ~60 fps, real time
            links.update(); viewer.sync()
            time.sleep(max(0.0, t - (time.perf_counter() - wall0)))
    R = d.xmat[r.base].reshape(3, 3)
    speed = float(d.qvel[r.qvel_root:r.qvel_root + 2] @ R[:2, 0])
    ok = not failed and tilt < 0.6 and abs(speed - v) < 0.15 and bot.mode == DRIVE
    return ok, clear * 100, air, math.degrees(tilt), speed


if a.view:
    from mujoco import viewer as mjv
    with mjv.launch_passive(m, d) as vw:
        while vw.is_running():
            trial(0.4, np.random.default_rng(), vw)
else:
    for v in (0.0, 0.4, 0.8):
        rng = np.random.default_rng(1)
        res = np.array([trial(v, rng) for _ in range(a.trials)], float)
        print(f"speed {v:.1f} m/s: stable {int(res[:, 0].sum())}/{a.trials} | wheel clearance {res[:, 1].mean():.1f} cm"
              f" | airtime {res[:, 2].mean():.2f} s | worst tilt {res[:, 3].max():.1f} deg | end speed {res[:, 4].mean():.2f}", flush=True)
