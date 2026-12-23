"""Run several WheelLegEnv (each holding many robots) in worker processes: use all your CPU cores."""
import multiprocessing as mp
import os
import sys

import numpy as np

SIM = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "sim"))
sys.path.insert(0, SIM)


def _worker(conn, kw):
    sys.path.insert(0, SIM)
    from wheelleg_env import WheelLegEnv
    env = WheelLegEnv(**kw)
    while True:
        cmd, arg = conn.recv()
        if cmd == "reset":
            conn.send(env.reset()[0])
        elif cmd == "step":
            conn.send(env.step(arg))
        elif cmd == "difficulty":
            env.set_difficulty(arg); conn.send(True)
        elif cmd == "close":
            conn.close(); return


class ParallelEnv:
    def __init__(self, n_procs, robots_per_proc, seed=0, **kw):
        self.n_procs, self.per = n_procs, robots_per_proc
        self.n = n_procs * robots_per_proc
        if n_procs == 1:                                   # no subprocess overhead / easier debugging
            from wheelleg_env import WheelLegEnv
            self.local = WheelLegEnv(robots_per_proc, seed=seed, **kw)
            return
        self.local = None
        ctx = mp.get_context("spawn")
        self.conns, self.procs = [], []
        for k in range(n_procs):
            a, b = ctx.Pipe()
            p = ctx.Process(target=_worker, args=(b, dict(n_robots=robots_per_proc, seed=seed + 1000 * k, **kw)), daemon=True)
            p.start(); self.conns.append(a); self.procs.append(p)

    def reset(self):
        if self.local:
            return self.local.reset()[0]
        for c in self.conns: c.send(("reset", None))
        return np.concatenate([c.recv() for c in self.conns])

    def step(self, actions):
        if self.local:
            return self.local.step(actions)
        for k, c in enumerate(self.conns):
            c.send(("step", actions[k * self.per:(k + 1) * self.per]))
        res = [c.recv() for c in self.conns]
        obs = np.concatenate([r[0] for r in res]); rew = np.concatenate([r[1] for r in res])
        term = np.concatenate([r[2] for r in res]); trunc = np.concatenate([r[3] for r in res])
        final = np.zeros_like(obs); eps = []
        for k, r in enumerate(res):
            if r[4]["final_obs"] is not None:
                final[k * self.per:(k + 1) * self.per] = r[4]["final_obs"]
            eps += r[4]["episodes"]
        return obs, rew, term, trunc, {"final_obs": final, "episodes": eps}

    def set_difficulty(self, d):
        if self.local:
            self.local.set_difficulty(d); return
        for c in self.conns: c.send(("difficulty", d))
        for c in self.conns: c.recv()

    def close(self):
        if not self.local:
            for c in self.conns: c.send(("close", None))
