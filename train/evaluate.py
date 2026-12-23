#!/usr/bin/env python3
"""Success rate on seeded random terrain.   python train/evaluate.py [--policy FILE]   (no policy = PID balancer only)"""
import argparse
import numpy as np
import vec_env  # noqa: F401  (adds ../sim to sys.path)
from ppo import Policy
from wheelleg_env import WheelLegEnv, ACT_DIM

ap = argparse.ArgumentParser(description=__doc__)
ap.add_argument("--policy"); ap.add_argument("--episodes", type=int, default=100)
a = ap.parse_args()
pol = Policy(a.policy) if a.policy else None
for dif in (0.0, 0.2, 0.4, 0.7, 1.0):
    env = WheelLegEnv(20, seed=123, difficulty=dif)
    obs, _ = env.reset()
    per, got = a.episodes // env.n, [[] for _ in range(env.n)]
    while min(map(len, got)) < per:            # equal quota per robot, so quick falls are not over-counted
        obs, _, te, tr, info = env.step(pol(obs.astype(np.float64)) if pol else np.zeros((env.n, ACT_DIM)))
        for i, e in zip(np.flatnonzero(te | tr), info["episodes"]):
            got[i].append(e)
    eps = [e for g in got for e in g[:per]]
    print(f"difficulty {dif:.1f} (stairs up to {dif * 12:4.1f} cm): success {np.mean([e['success'] for e in eps]):4.0%}"
          f"  progress {np.mean([e['progress'] for e in eps]):4.0%}  ({len(eps)} episodes)", flush=True)
