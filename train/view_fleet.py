#!/usr/bin/env python3
"""Watch many robots at once, each in its own lane, with terrain getting harder from lane to lane.

    python train/view_fleet.py --policy runs/stairs/best.npz      # a trained policy
    python train/view_fleet.py --scripted                          # PID balance + rule-based hop at stair edges
    python train/view_fleet.py --baseline                          # PID balance only (it will fail at stairs)
    python train/view_fleet.py --snapshot docs/fleet.png           # no window, save one picture
Options: --robots N, --max-rise 0.12, --steps 4 (number of stairs), --headless (print stats only)
macOS: use mjpython.
"""
import argparse
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import vec_env  # noqa: F401  (adds ../sim to sys.path)
import mujoco
from ppo import Policy
from scene import LinkAnimator
from terrain import CourseSpec
from wheelleg_env import WheelLegEnv, ACT_DIM

SCAN0 = 30            # index of the first height-scan value in the observation


def scripted_action(obs):
    """Rule-based hop: PID balance does the rest; trigger a hop when a step edge is <= 30 cm ahead."""
    a = np.zeros((len(obs), ACT_DIM))
    ahead = obs[:, SCAN0:SCAN0 + 2] / 2.0
    a[:, 6] = np.where((ahead.max(1) > 0.03), 1.0, -1.0)
    return a


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    g = ap.add_mutually_exclusive_group()
    g.add_argument("--policy"); g.add_argument("--scripted", action="store_true"); g.add_argument("--baseline", action="store_true")
    ap.add_argument("--robots", type=int, default=6)
    ap.add_argument("--max-rise", type=float, default=0.10)
    ap.add_argument("--steps", type=int, default=4)
    ap.add_argument("--headless", action="store_true")
    ap.add_argument("--seconds", type=float, default=30.0)
    ap.add_argument("--snapshot")
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()

    spec = CourseSpec(n_steps=a.steps)
    env = WheelLegEnv(a.robots, visuals=True, seed=a.seed, domain_rand=False, episode_s=a.seconds, spec=spec)
    n = a.robots
    env.lane_override = [dict(step_rise=a.max_rise * i / max(n - 1, 1), mu_slip=1.0 - 0.9 * i / max(n - 1, 1),
                              rough_amp=0.03 * i / max(n - 1, 1)) for i in range(n)]
    pol = Policy(a.policy) if a.policy else None
    obs, _ = env.reset()
    anims = [LinkAnimator(env.m, env.d, r) for r in env.ids]

    def act(o):
        if pol is not None:
            return pol(o.astype(np.float64))
        if a.scripted:
            return scripted_action(o)
        return np.zeros((n, ACT_DIM))

    def look():
        for an in anims:
            an.update()

    stats = []
    if a.headless or a.snapshot:
        for k in range(int(a.seconds / env.dt)):
            obs, r, te, tr, info = env.step(act(obs)); stats += info["episodes"]
            if a.snapshot and k == int(a.seconds / env.dt) - 1:
                look(); mujoco.mj_forward(env.m, env.d)
        print(f"{len(stats)} episodes finished; success {np.mean([e['success'] for e in stats]) if stats else 0:.2f}")
        if a.snapshot:
            rend = mujoco.Renderer(env.m, 720, 1280)
            cam = mujoco.MjvCamera(); cam.distance, cam.elevation, cam.azimuth = 9.5 + 0.7 * n, -28, 120
            cam.lookat[:] = [env.courses[0].length * 0.45, 0, 0.1]
            rend.update_scene(env.d, cam)
            from PIL import Image
            Image.fromarray(rend.render()).save(a.snapshot); print("saved", a.snapshot)
        return

    from mujoco import viewer as mjviewer
    with mjviewer.launch_passive(env.m, env.d) as v:
        v.cam.distance, v.cam.elevation, v.cam.azimuth = 9.0 + 0.7 * n, -28, 120
        v.cam.lookat[:] = [env.courses[0].length * 0.45, 0, 0.1]
        t_wall = time.perf_counter(); k = 0
        while v.is_running():
            obs, r, te, tr, info = env.step(act(obs)); k += 1
            for e in info["episodes"]:
                print(f"episode: progress {e['progress']:.2f} success {e['success']} rise {e['rise']*100:.0f} cm mu {e['mu']:.2f} hops {e['hops']}")
            look(); v.sync()
            ahead = k * env.dt - (time.perf_counter() - t_wall)
            if ahead > 0:
                time.sleep(ahead)


if __name__ == "__main__":
    main()
