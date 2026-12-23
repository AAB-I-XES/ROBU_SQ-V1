#!/usr/bin/env python3
"""Train a wheel-legged policy with PPO on many robots in parallel, with a terrain curriculum.

    python train/train.py --robots 64 --procs 4 --steps 20_000_000 --out runs/stairs
    python train/train.py --resume runs/stairs/latest.npz --out runs/stairs

Difficulty 0 = flat ground. It rises automatically (success rate > 70%) up to 1.0: 12 cm stairs, ice patches
(mu 0.08) and rough ground. Checkpoints: <out>/latest.npz, <out>/best.npz, log: <out>/log.csv
"""
import argparse
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from vec_env import ParallelEnv                          # also puts ../sim on sys.path
from ppo import PPO
from wheelleg_env import OBS_DIM, ACT_DIM


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--robots", type=int, default=32, help="total robots simulated in parallel")
    ap.add_argument("--procs", type=int, default=1, help="worker processes (use your CPU core count)")
    ap.add_argument("--steps", type=float, default=5e6, help="total robot-steps (50 per simulated second)")
    ap.add_argument("--horizon", type=int, default=64)
    ap.add_argument("--lr", type=float, default=3e-4)
    ap.add_argument("--hidden", type=int, nargs="+", default=[128, 128])
    ap.add_argument("--difficulty", type=float, default=0.0, help="starting difficulty 0..1")
    ap.add_argument("--no-curriculum", action="store_true")
    ap.add_argument("--episode-s", type=float, default=25.0)
    ap.add_argument("--scratch", action="store_true", help="learn everything from scratch (default: residual on top of the PID balancer)")
    ap.add_argument("--init-std", type=float, default=None, help="initial action noise (default 0.1 residual / 0.4 scratch)")
    ap.add_argument("--out", default="runs/default")
    ap.add_argument("--resume", default=None)
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)

    env = ParallelEnv(a.procs, a.robots // a.procs, seed=a.seed, difficulty=a.difficulty, episode_s=a.episode_s,
                       residual=not a.scratch)
    N, T = env.n, a.horizon
    if N != a.robots:
        print(f"note: using {N} robots ({a.robots} does not divide evenly over {a.procs} processes)")
    init_std = a.init_std or (0.4 if a.scratch else 0.1)
    ppo = PPO(OBS_DIM, ACT_DIM, tuple(a.hidden), seed=a.seed, lr=a.lr, init_log_std=float(np.log(init_std)))
    if a.resume:
        ppo.load(a.resume); print("resumed", a.resume)
    else:                                   # hop-trigger channel: rarely fires at first, but explores widely enough to find it
        ppo.log_std[:4] = np.log(init_std * 0.5); ppo.log_std[6] = np.log(0.5); ppo.pi.b[-1][6] = -1.0
    difficulty = a.difficulty
    state = os.path.join(a.out, "difficulty.txt")          # lets --resume continue the curriculum
    if a.resume and os.path.exists(state):
        difficulty = max(difficulty, float(open(state).read().split()[0]))
        env.set_difficulty(difficulty)
    obs = env.reset()
    log = open(os.path.join(a.out, "log.csv"), "a")
    if log.tell() == 0:
        log.write("iter,steps,fps,difficulty,episodes,mean_return,progress,success,fall_rate,kl\n")
    window, best, steps, it, t_start = [], -1e9, 0, 0, time.time()
    if a.resume and os.path.exists(state):
        saved = [float(x) for x in open(state).read().split()]
        if len(saved) > 1 and saved[0] == difficulty:
            best = saved[1]                                # don't overwrite best.npz with something worse
    O = np.zeros((T, N, OBS_DIM)); A = np.zeros((T, N, ACT_DIM)); LP = np.zeros((T, N)); R = np.zeros((T, N))
    V = np.zeros((T, N)); D = np.zeros((T, N))
    while steps < a.steps:
        t0 = time.time()
        for t in range(T):
            act, lp = ppo.act(obs)
            O[t], A[t], LP[t], V[t] = obs, act, lp, ppo.value(obs)
            obs, rew, term, trunc, info = env.step(act)
            if trunc.any():                                    # time-limit: bootstrap instead of "dying"
                rew = rew.copy(); rew[trunc] += ppo.gamma * ppo.value(info["final_obs"][trunc])
            R[t], D[t] = rew, (term | trunc)
            window += info["episodes"]
        steps += T * N
        adv, ret = ppo.gae(R, V, ppo.value(obs), D)
        ppo.norm.update(O.reshape(-1, OBS_DIM))
        stats = ppo.update(O.reshape(-1, OBS_DIM), A.reshape(-1, ACT_DIM), LP.reshape(-1), adv.reshape(-1), ret.reshape(-1))
        it += 1
        fps = T * N / (time.time() - t0)
        if len(window) >= max(20, N // 2):
            eps = window[-200:]
            mr = float(np.mean([e["ret"] for e in eps])); pr = float(np.mean([e["progress"] for e in eps]))
            sr = float(np.mean([e["success"] for e in eps])); fr = float(np.mean([e["fell"] for e in eps]))
            print(f"it {it:4d} steps {steps/1e6:6.2f}M fps {fps:6.0f} diff {difficulty:.2f} | ep {len(eps):3d} "
                  f"ret {mr:8.1f} progress {pr:4.2f} success {sr:4.2f} fell {fr:4.2f} | kl {stats.get('kl', 0):.4f} "
                  f"std {np.exp(ppo.log_std).mean():.2f}", flush=True)
            log.write(f"{it},{steps},{fps:.0f},{difficulty:.2f},{len(eps)},{mr:.2f},{pr:.3f},{sr:.3f},{fr:.3f},{stats.get('kl', 0):.5f}\n"); log.flush()
            if mr > best:
                best = mr; ppo.save(os.path.join(a.out, "best.npz"))
            if not a.no_curriculum and len(window) >= 40:
                if sr > 0.7 and difficulty < 1.0:
                    difficulty = min(1.0, difficulty + 0.1); env.set_difficulty(difficulty); window.clear(); best = -1e9
                    print(f"   -> curriculum: difficulty up to {difficulty:.1f}", flush=True)
                elif sr < 0.1 and fr > 0.8 and difficulty > a.difficulty:
                    difficulty = max(a.difficulty, difficulty - 0.05); env.set_difficulty(difficulty); window.clear()
            window = window[-400:]
        if it % 10 == 0:
            open(state, "w").write(f"{difficulty} {best}")
            ppo.save(os.path.join(a.out, "latest.npz"))
    ppo.save(os.path.join(a.out, "latest.npz"))
    open(state, "w").write(f"{difficulty} {best}")
    env.close()
    print(f"done: {steps/1e6:.2f}M robot-steps in {(time.time()-t_start)/60:.1f} min -> {a.out}/latest.npz")


if __name__ == "__main__":
    main()
