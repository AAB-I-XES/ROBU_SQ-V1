"""LQR balance + 4 PID loops (height, roll, heading, yaw rate) + jump state machine, for the simulator.
Uses simulator ground truth for speed, attitude and wheel contact."""
import math
import mujoco
import numpy as np

import scene
from baseline import PID
from scene import H_DEF, WHEEL_R, leg_ik

DRIVE, CROUCH, PUSH, FLIGHT, LAND = range(5)
LEGS = ("hip_L", "knee_L", "hip_R", "knee_R")

# Roller-skating style. The legs have only hip + knee (no sideways joint), so the stride is fore/aft:
# one foot glides ahead while the other trails, then they swap.
SKATE = dict(
    stride=0.050,      # [m] max fore/aft offset of each foot
    crouch=0.030,      # [m] skater's bent-knee stance below the commanded height
    bob=0.006,         # [m] both legs dip as the feet pass each other
    cycle=0.90,        # [m] ground covered per full left+right stride
    f_max=1.1,         # [Hz] cadence limit
    turn_lead=0.030,   # [m] inside foot leads in a turn
    lean=1.0,          # 1.0 = bank by atan(v*w/g) into turns
    settle=1.5,       # [s] glide with feet together before a jump
    recover=1.5,       # [s] no striding right after a landing
    half_track=0.14,   # [m] used to turn a bank angle into a leg-length difference
)


def lqr_gain(A, B, Q, R, dt):
    Ad, Bd = np.eye(len(A)) + A * dt + A @ A * dt * dt / 2, (np.eye(len(A)) * dt + A * dt * dt / 2) @ B
    P = Q.copy()
    for _ in range(20000):
        K = np.linalg.solve(R * dt + Bd.T @ P @ Bd, Bd.T @ P @ Ad)
        Pn = Q * dt + Ad.T @ P @ (Ad - Bd @ K)
        if np.abs(Pn - P).max() < 1e-9:
            break
        P = Pn
    return K[0]


# fk_p, fk_d, fk_spin: in-flight pitch and wheel-speed gains; push_h, crouch_h: jump stroke [m]; land_h: absorb height
TUNE = dict(q_x=0.671, q_v=14.0, q_th=22.4, q_w=0.5, fk_p=30.0, fk_d=1.95, fk_spin=0.024, push_h=0.41, crouch_h=0.28, land_h=0.339, t_crouch=0.30, t_land=0.35)


class Robot:
    def __init__(self, m, d, r, tune=None, skate=False):
        self.skate = skate
        t = self.tune = {**TUNE, **(tune or {})}
        Q, R = (t["q_x"], t["q_v"], t["q_th"], t["q_w"]), 1.0
        self.m, self.d, self.r, self.dt = m, d, r, m.opt.timestep
        self.wheels = [m.body(r.prefix + f"wheel_{s}").id for s in "LR"]
        self.hs = np.linspace(0.26, 0.45, 10)
        self.table = np.array([self._design(h, np.diag(Q), np.array([[R]])) for h in self.hs])   # K(4), lean offset
        self.height = PID(0.3, 1.5, 0.0, 0.04, 0.05)     # 1: ride height  -> leg length trim [m]
        self.roll = PID(0.30, 0.20, 0.03, 0.04, 0.06)    # 2: roll         -> left/right leg difference [m]
        self.heading = PID(2.5, 0.0, 0.0, 0.0, 1.0)      # 3: heading/lane -> yaw-rate command [rad/s]
        self.yaw = PID(0.9, 0.5, 0.0, 1.0, 1.5)          # 4: yaw rate     -> wheel torque difference [Nm]
        self.reset()

    def _design(self, h, Q, R):
        """Planar wheeled inverted pendulum built from the model's masses at leg height h."""
        m, r = self.m, self.r
        d = mujoco.MjData(m)
        d.qpos[:] = m.qpos0
        d.qpos[r.qpos_root + 3:r.qpos_root + 7] = (1, 0, 0, 0)
        hip, knee = leg_ik(h)
        for k, q in zip(LEGS, (hip, knee, hip, knee)):
            d.qpos[r.q_adr[k]] = q
        mujoco.mj_forward(m, d)
        bodies = [b for b in range(1, m.nbody) if m.body_rootid[b] == m.body_rootid[r.base]]
        upper = [b for b in bodies if b not in self.wheels]
        axle = d.xpos[self.wheels].mean(0)
        M = m.body_mass[upper].sum()
        com = (m.body_mass[upper, None] * d.xipos[upper]).sum(0) / M
        I = 0.0
        for b in upper:
            Rm = d.ximat[b].reshape(3, 3)
            off = d.xipos[b] - com
            I += (Rm @ np.diag(m.body_inertia[b]) @ Rm.T)[1, 1] + m.body_mass[b] * (off[0] ** 2 + off[2] ** 2)
        mw = m.body_mass[self.wheels].sum()
        Iw = sum(m.body_inertia[b].max() for b in self.wheels) + 0.002
        dx, dz = com[0] - axle[0], com[2] - axle[2]
        l = math.hypot(dx, dz)
        H = np.array([[M + mw + Iw / WHEEL_R ** 2, M * l], [M * l, I + M * l * l]])
        g_col = np.linalg.solve(H, [0.0, M * 9.81 * l])
        u_col = np.linalg.solve(H, [1.0 / WHEEL_R, -1.0])
        A = np.zeros((4, 4)); B = np.zeros((4, 1))
        A[0, 1] = A[2, 3] = 1.0
        A[1, 2], A[3, 2] = g_col
        B[1, 0], B[3, 0] = u_col
        return np.append(lqr_gain(A, B, Q, R, self.dt), math.atan2(dx, dz))

    def reset(self, h=H_DEF):
        for p in (self.height, self.roll, self.heading, self.yaw):
            p.reset()
        self.mode, self.t, self.x_err, self.h_cmd = DRIVE, 0.0, 0.0, h
        self.phase = self.amp = self.lead = self.low = self.lean = 0.0
        self.pending, self.glide, self.recover, self.still = False, False, 0.0, SKATE["settle"]

    def jump(self):
        """Jump. While skating, first bring the feet together, then run the normal jump."""
        if self.mode == DRIVE:
            self.pending = True

    def gathered(self):
        return max(abs(self.amp), abs(self.lead), self.low, abs(self.lean) * 0.14) < 0.002

    def grounded(self):
        d, ids = self.d, set(self.wheels)
        for c in d.contact[:d.ncon]:
            b1, b2 = self.m.geom_bodyid[c.geom1], self.m.geom_bodyid[c.geom2]
            if (b1 in ids) != (b2 in ids):
                return True
        return False

    def _skate(self, v, v_cmd, w_cmd, ground):
        """Update the stride. Returns (left foot offset, right foot offset, height change)."""
        s, dt = SKATE, self.dt
        on = self.skate and self.mode == DRIVE and ground and not self.pending and self.recover == 0.0 and not self.glide
        go = float(np.clip((min(abs(v), abs(v_cmd)) - 0.05) / 0.35, 0.0, 1.0)) if on else 0.0
        turn = float(np.clip(w_cmd / 1.2, -1.0, 1.0)) * go

        def slew(x, target, rate):
            return x + float(np.clip(target - x, -rate * dt, rate * dt))

        rate = 0.10
        self.amp = slew(self.amp, s["stride"] * go * (1.0 - 0.5 * abs(turn)), rate)
        self.lead = slew(self.lead, s["turn_lead"] * turn, rate)
        self.low = slew(self.low, s["crouch"] * go, 0.10)
        self.lean = slew(self.lean, -s["lean"] * math.atan(v * w_cmd / 9.81) if on else 0.0, 0.5)
        if go > 0.0:
            self.phase = (self.phase + 2 * math.pi * min(abs(v) / s["cycle"], s["f_max"]) * dt) % (2 * math.pi)
        stride = self.amp * math.sin(self.phase)
        bob = s["bob"] * self.amp / s["stride"] * math.cos(self.phase) ** 2
        return stride + self.lead, -stride - self.lead, -(self.low + bob)     # left turn: left foot leads

    def step(self, v_cmd, h_cmd=H_DEF, y_ref=0.0, w_cmd=None):
        d, r, dt = self.d, self.r, self.dt
        R = d.xmat[r.base].reshape(3, 3)
        pitch = math.atan2(-R[2, 0], math.hypot(R[0, 0], R[1, 0]))
        roll = math.atan2(R[2, 1], R[2, 2])
        heading = math.atan2(R[1, 0], R[0, 0])
        gyro = d.qvel[r.qvel_root + 3:r.qvel_root + 6]
        fwd = R[:2, 0] / (np.linalg.norm(R[:2, 0]) + 1e-9)
        v = float(d.qvel[r.qvel_root:r.qvel_root + 2] @ fwd)
        ground = self.grounded()
        self.t += dt

        if self.mode == DRIVE:
            self.recover = max(0.0, self.recover - dt)
        self.still = self.still + dt if self.gathered() else 0.0     # time spent with feet together
        if self.pending and self.mode == DRIVE and self.still >= SKATE["settle"]:
            self.mode, self.t, self.pending = CROUCH, 0.0, False

        # jump state machine -> leg length
        target, rate = h_cmd, 0.3
        if self.mode == CROUCH:
            target, rate = self.tune["crouch_h"], 0.6
            if self.t > self.tune["t_crouch"]:
                self.mode, self.t = PUSH, 0.0
        elif self.mode == PUSH:
            target, rate = self.tune["push_h"], 3.0
            if (not ground and self.t > 0.03) or self.t > 0.16:
                self.mode, self.t = FLIGHT, 0.0
        elif self.mode == FLIGHT:                 # tuck, then reach down again for the landing
            target, rate = (0.31, 2.0) if self.t < 0.10 else (0.40, 1.0)
            if (ground and self.t > 0.08) or self.t > 0.6:
                self.mode, self.t = LAND, 0.0
        elif self.mode == LAND:                   # give way, then stand up slowly
            target, rate = self.tune["land_h"], 0.7
            if self.t > self.tune["t_land"]:
                self.mode, self.t, self.recover = DRIVE, 0.0, SKATE["recover"]
        self.h_cmd += float(np.clip(target - self.h_cmd, -rate * dt, rate * dt))

        if w_cmd is None:                         # no steering command: hold the line y = y_ref
            w_cmd = self.heading(math.atan(-(d.qpos[r.qpos_root + 1] - y_ref)) * 0.6 - heading, dt)
        if self.skate and (self.mode != DRIVE or self.recover > 0.0):
            w_cmd = 0.0                               # skating: hold straight through a jump and its landing
        xL, xR, dz = self._skate(v, v_cmd, w_cmd, ground)

        trim = dh = 0.0
        if self.mode == DRIVE and ground:
            meas = d.xpos[r.base, 2] - d.xpos[self.wheels, 2].mean()
            trim = self.height(h_cmd - self.low - meas, dt) if abs(self.h_cmd - h_cmd) < 0.005 else self.height.i
        if self.mode != FLIGHT and ground:
            dh = self.roll(roll - self.lean, dt, gyro[0]) - math.tan(self.lean) * SKATE["half_track"]
        hL, hR = (float(np.clip(self.h_cmd + trim + dz + s * dh, 0.26, 0.45)) for s in (-1, 1))
        for k, q in zip(LEGS, (*leg_ik(hL, xL), *leg_ik(hR, xR))):
            d.ctrl[r.act[k]] = q

        # wheels: LQR on the ground, reaction-wheel pitch damping in the air
        K = [np.interp(self.h_cmd + dz, self.hs, self.table[:, i]) for i in range(5)]
        theta = pitch + K[4]
        if ground:
            self.x_err = float(np.clip(self.x_err + (v - v_cmd) * dt, -0.3, 0.3))
            tau = -(K[0] * self.x_err + K[1] * (v - v_cmd) + K[2] * theta + K[3] * gyro[1])
        else:
            spin = d.qvel[[r.v_adr["wheel_L"], r.v_adr["wheel_R"]]].mean()
            tau = (self.tune["fk_p"] * theta + self.tune["fk_d"] * gyro[1]
                   - self.tune["fk_spin"] * (spin - v_cmd / WHEEL_R))
            self.x_err = 0.0
        dt_w = self.yaw(w_cmd - gyro[2], dt) if ground else 0.0
        for s, sign in (("L", -1), ("R", 1)):
            d.ctrl[r.act[f"wheel_{s}"]] = float(np.clip(tau / 2 + sign * dt_w, -4.0, 4.0))
