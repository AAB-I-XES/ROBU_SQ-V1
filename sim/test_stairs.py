#!/usr/bin/env python3
"""Automatic hop on a 4-step staircase (4.8 cm steps).   python sim/test_stairs.py [--view] [--rise 0.048]
The robot looks ahead at the terrain height (standing in for a distance sensor) and hops when a step is close."""
import argparse, math, time
import mujoco
import numpy as np

import scene
from lqr_control import Robot, DRIVE
from terrain import CourseSpec

STAIR = dict(v=0.5, dist=0.15, t_crouch=0.30, t_land=0.35)        # approach speed, trigger distance, jump timing


def run(rise, seed, p=STAIR, viewer=None, world=None):
    m, d, c, r = world
    rng = np.random.default_rng(seed)
    c.set_params(step_rise=rise, mu_slip=1.0, rough_amp=0.0, rough_seed=0); c.apply(m)
    scene.reset_robot(m, d, r, c, h=0.385, yaw=rng.uniform(-0.03, 0.03))
    d.qpos[r.qpos_root] = c.x0 + c.u_up - 1.2 + rng.uniform(-0.05, 0.05)
    bot = Robot(m, d, r, {k: p[k] for k in ("t_crouch", "t_land")}); mujoco.mj_forward(m, d)
    links = scene.LinkAnimator(m, d, r)
    hit = set(r.base_geoms) | set(r.leg_geoms)
    goal = c.x0 + c.u_top + 0.3                                    # standing on the top platform
    hops, x_max, wall0 = 0, 0.0, time.perf_counter()
    for i in range(int(9.0 / m.opt.timestep)):
        x, y = d.qpos[r.qpos_root], d.qpos[r.qpos_root + 1]
        x_max = max(x_max, x)
        if bot.mode == DRIVE and c.height(x + p["dist"], y) > c.height(x, y) + 0.015 and bot.grounded():
            bot.jump(); hops += 1
        bot.step(p["v"] if x < goal + 0.2 else 0.0, y_ref=c.y0)
        mujoco.mj_step(m, d)
        if viewer and i % 8 == 0:
            links.update(); viewer.sync(); time.sleep(max(0.0, i * m.opt.timestep - (time.perf_counter() - wall0)))
        fell = d.xmat[r.base][8] < math.cos(0.8) or any((k.geom1 in hit) != (k.geom2 in hit) for k in d.contact[:d.ncon])
        if fell:
            return False, hops, x_max - c.x0 - c.u_up
        if x > goal and bot.mode == DRIVE:
            return True, hops, x - c.x0 - c.u_up
    return False, hops, x_max - c.x0 - c.u_up


def make_world():
    m, d, courses, ids = scene.build(1, CourseSpec(top_len=2.0))
    return m, d, courses[0], ids[0]


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--view", action="store_true"); ap.add_argument("--rise", type=float, default=0.048)
    ap.add_argument("--trials", type=int, default=30)
    a = ap.parse_args()
    world = make_world()
    if a.view:
        from mujoco import viewer as mjv
        with mjv.launch_passive(world[0], world[1]) as vw:
            vw.cam.lookat[:] = (world[2].x0 + world[2].u_up + 0.6, world[2].y0, 0.3); vw.cam.distance = 3.0
            vw.cam.azimuth, vw.cam.elevation = 90, -15
            seed = 0
            while vw.is_running():
                ok, hops, _ = run(a.rise, seed, viewer=vw, world=world); seed += 1
                print("reached the top" if ok else "failed", f"({hops} hops)")
                time.sleep(1.0)
    else:
        res = [run(a.rise, s, world=world) for s in range(a.trials)]
        print(f"{a.rise * 100:.1f} cm stairs: reached the top {sum(x[0] for x in res)}/{a.trials}"
              f" | average hops {np.mean([x[1] for x in res]):.1f}")
