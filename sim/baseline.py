"""Classical balance controller for the v6 robot: speed -> pitch -> wheel torque, yaw PI, and *independent*
per-leg heights with roll levelling. Used as a baseline, as a teacher for the learner, and in tests."""
import math

import numpy as np

from scene import H_DEF, H_MAX, H_MIN, WHEEL_R, leg_ik


class PID:
    def __init__(self, kp, ki=0.0, kd=0.0, i_lim=1e9, out_lim=1e9):
        self.kp, self.ki, self.kd, self.i_lim, self.out_lim, self.i = kp, ki, kd, i_lim, out_lim, 0.0

    def reset(self):
        self.i = 0.0

    def __call__(self, err, dt, derr=0.0):
        self.i = float(np.clip(self.i + err * dt * self.ki, -self.i_lim, self.i_lim))
        return float(np.clip(self.kp * err + self.i + self.kd * derr, -self.out_lim, self.out_lim))


class Balancer:
    WHEEL_MAX = 4.0

    def __init__(self, model, data, ids):
        self.m, self.d, self.ids = model, data, ids
        self.pid_pitch = PID(38.0, 3.0, 2.6, 1.5, self.WHEEL_MAX)
        self.pid_vel = PID(0.35, 0.15, 0.0, 0.15, 0.25)
        self.pid_yaw = PID(0.9, 0.5, 0.0, 1.0, 2.0)
        self.k_roll, self.kd_roll = 0.35, 0.05          # roll levelling: metres of leg-length difference per rad
        self.h_now = {"L": H_DEF, "R": H_DEF}
        self.cmd = dict(v=0.0, w=0.0, h=H_DEF, hL=None, hR=None, roll_level=True)

    def reset(self):
        for p in (self.pid_pitch, self.pid_vel, self.pid_yaw):
            p.reset()
        self.h_now = {"L": H_DEF, "R": H_DEF}

    def state(self):
        d, ids = self.d, self.ids
        R = d.xmat[ids.base].reshape(3, 3)
        pitch = math.atan2(-R[2, 0], math.hypot(R[0, 0], R[1, 0]))
        roll = math.atan2(R[2, 1], R[2, 2])
        gyro = d.sensordata[ids.gyro:ids.gyro + 3]
        fwd = R[:2, 0] / (np.linalg.norm(R[:2, 0]) + 1e-9)
        v = float(d.qvel[ids.qvel_root] * fwd[0] + d.qvel[ids.qvel_root + 1] * fwd[1])
        return pitch, roll, gyro, v

    def step(self, dt):
        """Compute and write this robot's actuator targets. Returns (pitch, v, fallen)."""
        d, ids, c = self.d, self.ids, self.cmd
        pitch, roll, gyro, v = self.state()
        if abs(pitch) > 0.9:
            d.ctrl[ids.act["wheel_L"]] = d.ctrl[ids.act["wheel_R"]] = 0.0
            return pitch, v, True
        # legs: independent heights (default: common height +/- roll levelling)
        lev = (self.k_roll * roll + self.kd_roll * gyro[0]) if c["roll_level"] else 0.0
        tgt = {"L": (c["hL"] if c["hL"] is not None else c["h"] - lev),
               "R": (c["hR"] if c["hR"] is not None else c["h"] + lev)}
        for s in "LR":
            self.h_now[s] += float(np.clip(tgt[s] - self.h_now[s], -0.3 * dt, 0.3 * dt))
            hip, knee = leg_ik(self.h_now[s])
            d.ctrl[ids.act[f"hip_{s}"]], d.ctrl[ids.act[f"knee_{s}"]] = hip, knee
        pref = self.pid_vel(c["v"] - v, dt)
        u = self.pid_pitch(pitch - pref, dt, gyro[1])
        ty = self.pid_yaw(c["w"] - gyro[2], dt)
        d.ctrl[ids.act["wheel_L"]] = float(np.clip(u - ty, -self.WHEEL_MAX, self.WHEEL_MAX))
        d.ctrl[ids.act["wheel_R"]] = float(np.clip(u + ty, -self.WHEEL_MAX, self.WHEEL_MAX))
        return pitch, v, False
