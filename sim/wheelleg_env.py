"""Batched RL environment: N wheel-legged robots in ONE MuJoCo scene, each on its own terrain lane.

    obs, info = env.reset()
    obs, rew, terminated, truncated, info = env.step(actions)      # actions: (N, 6) in [-1, 1]

Action (per robot, 7): target hip/knee offsets of the LEFT and RIGHT leg independently, the two wheel torques, and a
    HOP trigger:  [hip_L, knee_L, hip_R, knee_R, wheel_L, wheel_R, hop]   (hop > 0.5 starts crouch->push->flight->land)
Observation (per robot, 38): hop phase (1) + gravity in body frame (3), gyro (3), body-frame linear velocity (3), leg joint angles
    relative to default (4), all 6 joint velocities (6), last action (6), command v/w/h (3), terrain height scan
    ahead of the robot (8).  Finished robots are reset individually (info["final_obs"] holds their last obs).
"""
from __future__ import annotations

import math

import mujoco
import numpy as np

import scene
from baseline import Balancer
from skills import Hop
from scene import H_DEF, WHEEL_R, leg_ik, MOTOR
from terrain import CourseSpec

SCAN_X = np.array([0.15, 0.30, 0.45, 0.60, 0.80, 1.00, 1.25, 1.50])
OBS_DIM, ACT_DIM = 38, 7
HIP_SCALE, KNEE_SCALE = 0.9, 1.2          # rad of joint-target change for an action of +-1
MAX_STEP_RISE = 0.12                      # difficulty 1.0 -> stairs up to 12 cm
MIN_MU_SLIP = 0.08
LEG_ALPHA = 0.12                          # low-pass on leg commands (per 20 ms step): smooth, motor-friendly motion


class WheelLegEnv:
    DECIM = 10                             # 10 x 2 ms physics = 50 Hz policy

    def __init__(self, n_robots=8, visuals=False, seed=0, difficulty=0.0, domain_rand=True, episode_s=20.0,
                 spec: CourseSpec | None = None, lane_gap=0.6, residual=True):
        self.n = n_robots
        self.residual = residual                       # True: action = correction ON TOP of the classical balancer
        self.rng = np.random.default_rng(seed)
        self.m, self.d, self.courses, self.ids = scene.build(n_robots, spec, visuals, seed, lane_gap)
        self.bal = [Balancer(self.m, self.d, r) for r in self.ids] if residual else None
        self.dt = self.m.opt.timestep * self.DECIM
        self.max_steps = int(episode_s / self.dt)
        self.difficulty = difficulty
        self.dr = domain_rand
        m = self.m
        self.act_idx = np.array([[r.act[k] for k in ("hip_L", "knee_L", "hip_R", "knee_R", "wheel_L", "wheel_R")] for r in self.ids])
        self.n_hops = np.zeros(len(self.ids), int)
        self.q_idx = np.array([[r.q_adr[k] for k in ("hip_L", "knee_L", "hip_R", "knee_R", "wheel_L", "wheel_R")] for r in self.ids])
        self.v_idx = np.array([[r.v_adr[k] for k in ("hip_L", "knee_L", "hip_R", "knee_R", "wheel_L", "wheel_R")] for r in self.ids])
        self.base_ids = np.array([r.base for r in self.ids])
        self.wheel_bodies = np.array([[m.body(r.prefix + f"wheel_{s}").id for s in "LR"] for r in self.ids])
        self.hops = [Hop() for _ in self.ids]
        self.root_v = np.array([r.qvel_root for r in self.ids])
        hip0, knee0 = leg_ik(H_DEF)
        self.q0 = np.array([hip0, knee0, hip0, knee0])
        self.q_lo = np.array([m.jnt_range[m.joint(self.ids[0].prefix + k).id] for k in ("hip_L", "knee_L", "hip_R", "knee_R")])
        self.scale = np.array([HIP_SCALE, KNEE_SCALE, HIP_SCALE, KNEE_SCALE])
        self.wheel_peak = MOTOR["wheel_peak"]
        # robot-id lookup per geom (for contact checks)
        self.geom_robot = -np.ones(m.ngeom, dtype=int)
        self.geom_is_body = np.zeros(m.ngeom, dtype=bool)
        for r in self.ids:
            for g in r.base_geoms:
                self.geom_robot[g] = r.i; self.geom_is_body[g] = True
            for g in r.leg_geoms:                                   # thighs / shanks scraping is also a failure
                self.geom_robot[g] = r.i; self.geom_is_body[g] = True
        # nominal parameters for randomisation
        self.m0 = {r.i: (m.body_mass[r.base], m.body_inertia[r.base].copy()) for r in self.ids}
        self.gain0 = m.actuator_gainprm[:, 0].copy(); self.bias0 = m.actuator_biasprm.copy(); self.fr0 = m.actuator_forcerange.copy()
        self.reset_buf = np.ones(self.n, bool)
        self.last_a = np.zeros((self.n, ACT_DIM)); self.prev_a = np.zeros((self.n, ACT_DIM))
        self.cmd = np.zeros((self.n, 3)); self.steps = np.zeros(self.n, int)
        self.ep_ret = np.zeros(self.n); self.x_start = np.zeros(self.n); self.x_max = np.zeros(self.n)
        self.delay = np.zeros(self.n, bool)
        self.leg_res = np.zeros((self.n, 4))
        self.lane_override = None                  # optional list of dicts (step_rise, mu_slip, rough_amp) per lane
        self.ground0 = np.zeros(self.n)
        self.set_difficulty(difficulty)

    # ------------------------------------------------------------------ curriculum / terrain
    def set_difficulty(self, d):
        self.difficulty = float(np.clip(d, 0.0, 1.0))

    def _randomise_terrain(self, i):
        c, dif = self.courses[i], self.difficulty
        if self.lane_override:
            c.set_params(rough_seed=int(self.rng.integers(1 << 30)), **self.lane_override[i]); c.apply(self.m); return
        c.set_params(step_rise=self.rng.uniform(0.0, dif * MAX_STEP_RISE),
                     mu_slip=1.0 - self.rng.uniform(0.0, 1.0) * dif * (1.0 - MIN_MU_SLIP),
                     rough_amp=self.rng.uniform(0.0, dif * 0.03), rough_seed=int(self.rng.integers(1 << 30)))
        c.apply(self.m)

    def _randomise_robot(self, i):
        r = self.ids[i]; m = self.m
        ms, mi = self.m0[i]
        k = self.rng.uniform(0.9, 1.15) if self.dr else 1.0
        m.body_mass[r.base] = ms * k; m.body_inertia[r.base] = mi * k
        kp = self.rng.uniform(0.8, 1.2) if self.dr else 1.0
        fs = self.rng.uniform(0.8, 1.0) if self.dr else 1.0
        for a in self.act_idx[i, :4]:
            m.actuator_gainprm[a, 0] = self.gain0[a] * kp
            m.actuator_biasprm[a, 1] = self.bias0[a, 1] * kp
            m.actuator_forcerange[a] = self.fr0[a] * fs
        self.delay[i] = self.dr and self.rng.random() < 0.5

    # ------------------------------------------------------------------ reset
    def _reset_idx(self, idx):
        for i in idx:
            self._randomise_terrain(i); self._randomise_robot(i)
            c, r = self.courses[i], self.ids[i]
            yaw = self.rng.uniform(-0.1, 0.1) if self.dr else 0.0
            h = H_DEF + (self.rng.uniform(-0.03, 0.03) if self.dr else 0.0)
            scene.reset_robot(self.m, self.d, r, c, h=h, yaw=yaw)
            self.cmd[i] = (self.rng.uniform(0.3, 0.9), 0.0, self.rng.uniform(0.34, 0.42))
            if self.bal:
                self.bal[i].reset(); self.bal[i].h_now = {"L": h, "R": h}
            self.hops[i] = Hop()
            self.steps[i] = 0; self.ep_ret[i] = 0.0; self.n_hops[i] = 0
            self.last_a[i] = 0; self.prev_a[i] = 0; self.leg_res[i] = 0
            self.x_start[i] = self.d.qpos[r.qpos_root]; self.x_max[i] = self.x_start[i]
        mujoco.mj_forward(self.m, self.d)
        for i in idx:
            self.ground0[i] = self.courses[i].height(self.d.qpos[self.ids[i].qpos_root], self.d.qpos[self.ids[i].qpos_root + 1])

    def reset(self):
        self._reset_idx(range(self.n))
        return self._obs(), {}

    # ------------------------------------------------------------------ observation
    def _obs(self):
        d = self.d
        R = d.xmat[self.base_ids].reshape(-1, 3, 3)
        grav = -R[:, 2, :]                                                  # gravity direction in body frame
        vel_b = np.einsum("nji,nj->ni", R, d.qvel[self.root_v[:, None] + np.arange(3)])
        gyro = d.qvel[self.root_v[:, None] + 3 + np.arange(3)]
        q = d.qpos[self.q_idx[:, :4]] - self.q0
        qd = d.qvel[self.v_idx]
        pos = d.qpos[np.array([r.qpos_root for r in self.ids])[:, None] + np.arange(2)]
        scan = np.empty((self.n, len(SCAN_X)))
        for i, c in enumerate(self.courses):
            g0 = c.height(pos[i, 0], pos[i, 1])
            scan[i] = [c.height(pos[i, 0] + dx, pos[i, 1]) - g0 for dx in SCAN_X]
        phase = np.array([[h.phase / 4.0] for h in self.hops])
        o = np.concatenate([phase, grav, 0.25 * gyro, vel_b, q, 0.05 * qd, self.last_a, self.cmd, 2.0 * scan], axis=1)
        if self.dr:
            o[:, 1:4] += self.rng.normal(0, 0.01, (self.n, 3)); o[:, 4:7] += self.rng.normal(0, 0.01, (self.n, 3))
            o[:, 7:10] += self.rng.normal(0, 0.03, (self.n, 3))
        return o.astype(np.float32)

    # ------------------------------------------------------------------ step
    def step(self, actions):
        a = np.clip(np.asarray(actions, dtype=np.float64), -1.0, 1.0)
        applied = np.where(self.delay[:, None], self.prev_a, a)             # 1-step actuation latency on some robots
        self.leg_res += LEG_ALPHA * (self.scale * applied[:, :4] - self.leg_res)
        if self.bal:                                                        # classical controller sets the baseline ...
            Rb = self.d.xmat[self.base_ids].reshape(-1, 3, 3)
            yaw = np.arctan2(Rb[:, 1, 0], Rb[:, 0, 0])
            for i, b in enumerate(self.bal):
                y_err = self.d.qpos[self.ids[i].qpos_root + 1] - self.courses[i].y0
                psi_des = float(np.clip(-1.0 * y_err, -0.3, 0.3))          # steer back to the lane centre line
                w = self.cmd[i, 1] + float(np.clip(2.5 * (psi_des - yaw[i]), -1.0, 1.0))
                b.cmd.update(v=self.cmd[i, 0], w=w, h=self.cmd[i, 2])
                b.step(self.dt)
            base = self.d.ctrl[self.act_idx].copy()
            tgt = np.clip(base[:, :4] + self.leg_res, self.q_lo[:, 0], self.q_lo[:, 1])   # ... policy adds to it
            wheel = np.clip(base[:, 4:6] + applied[:, 4:6] * self.wheel_peak, -self.wheel_peak, self.wheel_peak)
        else:
            tgt = np.clip(self.q0 + self.leg_res, self.q_lo[:, 0], self.q_lo[:, 1])
            wheel = applied[:, 4:6] * self.wheel_peak
        # hop skill: while a hop is running it owns the leg targets (the balancer keeps the wheels)
        for i, hp in enumerate(self.hops):
            if a[i, 6] > 0.5:
                if hp.trigger():
                    self.n_hops[i] += 1
            wb = self.wheel_bodies[i]
            gz = self.courses[i].height(self.d.qpos[self.ids[i].qpos_root], self.d.qpos[self.ids[i].qpos_root + 1])
            grounded = (self.d.xpos[wb, 2].min() - WHEEL_R - gz) < 0.012
            hh = hp.step(self.dt, grounded, self.cmd[i, 2])
            if hh is not None:
                hip, knee = leg_ik(hh)
                tgt[i] = (hip, knee, hip, knee)
                if self.bal:
                    self.bal[i].h_now = {"L": hh, "R": hh}
        self.d.ctrl[self.act_idx[:, :4]] = tgt
        self.d.ctrl[self.act_idx[:, 4:6]] = wheel
        x_prev = self.d.qpos[[r.qpos_root for r in self.ids]].copy()
        mujoco.mj_step(self.m, self.d, nstep=self.DECIM)
        self.prev_a = a.copy()

        d = self.d
        R = d.xmat[self.base_ids].reshape(-1, 3, 3)
        grav = -R[:, 2, :]
        pos = d.qpos[np.array([r.qpos_root for r in self.ids])[:, None] + np.arange(3)]
        vel_b = np.einsum("nji,nj->ni", R, d.qvel[self.root_v[:, None] + np.arange(3)])
        wz = d.qvel[self.root_v + 5]
        gnd = np.array([c.height(pos[i, 0], pos[i, 1]) for i, c in enumerate(self.courses)])
        hgt = pos[:, 2] - gnd - WHEEL_R                                     # hip-to-axle height (flight inflates it)
        tau = d.actuator_force[self.act_idx[:, :4]]

        # ---- reward
        v_err = vel_b[:, 0] - self.cmd[:, 0]
        r_vel = 1.0 * np.exp(-(v_err / 0.3) ** 2)
        r_yaw = 0.3 * np.exp(-((wz - self.cmd[:, 1]) / 0.5) ** 2)
        r_up = -1.5 * (grav[:, 0] ** 2 + grav[:, 1] ** 2)
        r_h = -3.0 * (np.clip(hgt, 0.0, 0.5) - self.cmd[:, 2]) ** 2 * (np.array([not h.active for h in self.hops]))
        dx = pos[:, 0] - x_prev
        r_prog = 4.0 * np.clip(dx, -0.1, 0.1) / self.dt * 0.1
        r_tau = -2e-5 * (tau ** 2).sum(1)
        r_rate = -0.05 * ((a - self.last_a) ** 2).sum(1)
        r_alive = 0.5
        r_hop = -0.3 * (a[:, 6] > 0.5)                                      # discourage hop spamming
        rew = r_vel + r_yaw + r_up + r_h + r_prog + r_tau + r_rate + r_alive + r_hop

        # ---- termination
        tilt = np.arccos(np.clip(R[:, 2, 2], -1, 1))                         # angle between body z and world z
        fallen = tilt > 1.0
        low = (pos[:, 2] - gnd) < 0.24
        con = d.contact
        ncon = d.ncon
        hit = np.zeros(self.n, bool)
        if ncon:
            g1, g2 = con.geom1[:ncon], con.geom2[:ncon]
            for g_a, g_b in ((g1, g2), (g2, g1)):
                sel = self.geom_is_body[g_a] & (self.geom_robot[g_b] < 0)    # body/leg geom touching terrain
                if sel.any():
                    hit[self.geom_robot[g_a[sel]]] = True
        off_lane = np.array([abs(pos[i, 1] - c.y0) > c.spec.lane_width / 2 - 0.05 for i, c in enumerate(self.courses)])
        bad = fallen | low | hit | off_lane | ~np.isfinite(pos).all(1)
        self.x_max = np.maximum(self.x_max, pos[:, 0])
        end = np.array([pos[i, 0] > c.end_x - 0.8 for i, c in enumerate(self.courses)])
        rew = np.where(bad, rew - 5.0, rew)
        rew = np.where(end & ~bad, rew + 10.0, rew)
        self.steps += 1
        self.ep_ret += rew
        timeout = (self.steps >= self.max_steps) & ~bad & ~end
        done = bad | end | timeout
        self.last_a = a

        # command resampling every 4 s keeps the policy honest about v_cmd
        resample = (self.steps % int(4.0 / self.dt) == 0) & ~done
        if resample.any():
            self.cmd[resample, 0] = self.rng.uniform(0.3, 0.9, resample.sum())

        info = {"episodes": [], "final_obs": None}
        obs = self._obs()
        if done.any():
            info["final_obs"] = obs.copy()
            idx = np.flatnonzero(done)
            for i in idx:
                c = self.courses[i]
                prog = (self.x_max[i] - self.x_start[i]) / max(c.end_x - 0.8 - self.x_start[i], 1e-6)
                info["episodes"].append(dict(ret=float(self.ep_ret[i]), len=int(self.steps[i]), progress=float(min(prog, 1.0)),
                                             success=bool(end[i] & ~bad[i]), fell=bool(bad[i]), rise=c.spec.step_rise,
                                             mu=c.spec.mu_slip, surface=int(c.surface(pos[i, 0])), hops=int(self.n_hops[i]),
                                             why="tilt" if fallen[i] else "low" if low[i] else "body-contact" if hit[i] else "off-lane" if off_lane[i] else ""))
            self._reset_idx(idx)
            obs[idx] = self._obs()[idx]
        return obs, rew.astype(np.float32), bad | end, timeout, info


try:
    import gymnasium as gym
    from gymnasium import spaces

    class WheelLegGymEnv(gym.Env):
        """Single-robot Gymnasium wrapper (e.g. for Stable-Baselines3)."""
        metadata = {"render_modes": []}

        def __init__(self, difficulty=0.0, seed=0, **kw):
            self.e = WheelLegEnv(1, seed=seed, difficulty=difficulty, **kw)
            self.observation_space = spaces.Box(-np.inf, np.inf, (OBS_DIM,), np.float32)
            self.action_space = spaces.Box(-1.0, 1.0, (ACT_DIM,), np.float32)

        def reset(self, seed=None, options=None):
            super().reset(seed=seed)
            if seed is not None:
                self.e.rng = np.random.default_rng(seed)
            o, _ = self.e.reset()
            return o[0], {}

        def step(self, action):
            o, r, term, trunc, info = self.e.step(np.asarray(action)[None])
            if info["final_obs"] is not None:                   # SB3 expects the terminal obs here; env already reset
                info = {"terminal_observation": info["final_obs"][0], **info["episodes"][0]}
            return o[0], float(r[0]), bool(term[0]), bool(trunc[0]), info
except ImportError:                                                  # gymnasium is optional
    pass
