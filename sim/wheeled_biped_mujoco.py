#!/usr/bin/env python3
"""
Wheeled-biped self-balancing robot in MuJoCo  (PID cascade + keyboard teleop)
Visuals use the real CAD meshes (meshes/*.stl via robot.xml); physics uses simplified rigid bodies.

Install :  pip install mujoco numpy
Run     :  python sim/wheeled_biped_mujoco.py            (Linux / Windows)
           mjpython sim/wheeled_biped_mujoco.py          (macOS - required for the viewer)
Headless:  python sim/wheeled_biped_mujoco.py --headless  (scripted self-test, no window)
Needs ../model/robot.xml and ../model/meshes (already in this repo).

Keys (click the viewer window first):
    W / UP     faster forward          S / DOWN   faster backward
    A / LEFT   turn left               D / RIGHT  turn right
    E          raise body (legs extend)   Q       lower body (legs bend)
    X          stop (zero speed + turn)   R       reset robot
Each press changes the command a little step; press X to zero everything.

Control architecture (all PID, runs at 250 Hz):
    1. Velocity PI   : speed error      -> desired body pitch (lean)
    2. Pitch PID     : pitch error/rate -> common wheel torque       (self-balance)
    3. Yaw PI        : yaw-rate error   -> differential wheel torque (steering)
    4. Leg IK        : desired height   -> hip / knee position targets
"""
import argparse
import math
import sys
import time

import numpy as np
import mujoco

# ----------------------------------------------------------------------------
# Robot parameters (metres). Taken from the CAD model (robot.xml was generated from the same numbers).
# ----------------------------------------------------------------------------
import os
HERE = os.path.dirname(os.path.abspath(__file__))
HIP, INNER, HUB, PIN, KNEE = (0.013, 0.445), (-0.141, 0.257), (0.0, 0.06), (-0.094, 0.505), (-0.171, 0.302)  # (x, z)
LEG_Y = 0.11
WHEEL_R = 0.06
L_THIGH = math.hypot(INNER[0] - HIP[0], INNER[1] - HIP[1])     # 0.243
L_SHANK = math.hypot(HUB[0] - INNER[0], HUB[1] - INNER[1])     # 0.242
TX = HUB[0] - HIP[0]                                           # wheel axle sits 13 mm behind the hip
H_DEF = HIP[1] - HUB[1]                                        # 0.385 hip-to-axle height of the CAD pose
H_MIN, H_MAX = 0.31, 0.42
LINK_PAR = math.hypot(KNEE[0] - PIN[0], KNEE[1] - PIN[1])      # parallel link   (pin joint -> knee joint)
LINK_KNEE = math.hypot(INNER[0] - KNEE[0], INNER[1] - KNEE[1]) # knee link       (knee joint -> inner joint)
WHEEL_TORQUE_MAX = 4.0  # N*m per wheel


# ----------------------------------------------------------------------------
# PID helper
# ----------------------------------------------------------------------------
class PID:
    def __init__(self, kp, ki=0.0, kd=0.0, i_lim=None, out_lim=None):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.i_lim, self.out_lim = i_lim, out_lim
        self.i = 0.0

    def reset(self):
        self.i = 0.0

    def __call__(self, err, dt, derr=0.0):
        self.i += err * dt * self.ki
        if self.i_lim is not None:
            self.i = float(np.clip(self.i, -self.i_lim, self.i_lim))
        out = self.kp * err + self.i + self.kd * derr
        if self.out_lim is not None:
            out = float(np.clip(out, -self.out_lim, self.out_lim))
        return out


# ----------------------------------------------------------------------------
# Controller
# ----------------------------------------------------------------------------
class BalanceController:
    V_MAX, W_MAX = 1.2, 2.5          # command limits  [m/s], [rad/s]
    V_STEP, W_STEP, H_STEP = 0.15, 0.6, 0.02

    def __init__(self, model, data):
        self.m, self.d = model, data
        self.bid = model.body("base").id
        self.act = {n: model.actuator(n).id for n in
                    ("hip_L", "hip_R", "knee_L", "knee_R", "wheel_L", "wheel_R")}
        self.q_wheel = {s: model.joint(f"wheel_{s}").qposadr[0] for s in "LR"}
        self.shank_id = {s: model.body(f"shank_{s}").id for s in "LR"}
        self.mocap_id = {n: model.body(n).id for n in ("par_L", "par_R", "knl_L", "knl_R")}
        self._init_linkage()
        # ---- gains (tuned in simulation) ----
        self.pid_pitch = PID(kp=38.0, ki=3.0, kd=2.6, i_lim=1.5, out_lim=WHEEL_TORQUE_MAX)
        self.pid_vel = PID(kp=0.35, ki=0.15, i_lim=0.15, out_lim=0.25)   # speed err -> pitch ref [rad]
        self.pid_yaw = PID(kp=0.9, ki=0.5, i_lim=1.0, out_lim=2.0)
        self.v_cmd = self.w_cmd = 0.0
        self.h_cmd = H_DEF
        self.h_now = H_DEF
        self.reset_state()

    def reset_state(self):
        for p in (self.pid_pitch, self.pid_vel, self.pid_yaw):
            p.reset()
        self.v_cmd = self.w_cmd = 0.0
        self.h_cmd = self.h_now = H_DEF
        self.pitch_ref = 0.0

    # --------------------------- keyboard ---------------------------------
    def key(self, keycode):
        try:
            c = chr(keycode).upper()
        except ValueError:
            c = ""
        up, down, left, right = 265, 264, 263, 262      # GLFW arrow keys
        if c == "W" or keycode == up:
            self.v_cmd = min(self.v_cmd + self.V_STEP, self.V_MAX)
        elif c == "S" or keycode == down:
            self.v_cmd = max(self.v_cmd - self.V_STEP, -self.V_MAX)
        elif c == "A" or keycode == left:
            self.w_cmd = min(self.w_cmd + self.W_STEP, self.W_MAX)
        elif c == "D" or keycode == right:
            self.w_cmd = max(self.w_cmd - self.W_STEP, -self.W_MAX)
        elif c == "E":
            self.h_cmd = min(self.h_cmd + self.H_STEP, H_MAX)
        elif c == "Q":
            self.h_cmd = max(self.h_cmd - self.H_STEP, H_MIN)
        elif c == "X":
            self.v_cmd = self.w_cmd = 0.0
        elif c == "R":
            self.reset_robot()
            return
        else:
            return
        print(f"\rcmd  v={self.v_cmd:+.2f} m/s   yaw={self.w_cmd:+.2f} rad/s   height={self.h_cmd:.2f} m   ", end="", flush=True)

    def reset_robot(self):
        mujoco.mj_resetData(self.m, self.d)
        self.d.qpos[2] = HIP[1] + 0.01
        self.reset_state()
        self.set_legs(H_DEF)
        mujoco.mj_forward(self.m, self.d)
        self.update_visuals()

    # --------------------------- kinematics -------------------------------
    @staticmethod
    def leg_ik(h):
        """Hip-to-axle height h -> (hip, knee) angles. Planar 2-link IK; wheel axle is TX behind the hip."""
        h = float(np.clip(h, H_MIN, H_MAX))
        tx, tz = TX, -h
        D = math.hypot(tx, tz)
        gamma = math.atan2(-tx, -tz)
        delta = math.acos(np.clip((L_THIGH**2 + D**2 - L_SHANK**2) / (2 * L_THIGH * D), -1, 1))
        eps = math.acos(np.clip((L_SHANK**2 + D**2 - L_THIGH**2) / (2 * L_SHANK * D), -1, 1))
        alpha, beta = gamma + delta, gamma - eps          # thigh / shank absolute angles (knee bends backward)
        return alpha, beta - alpha

    # ---------- visual-only four-bar linkage (parallel link + knee link), animated each frame ----------
    def _init_linkage(self):
        self.P = np.array([PIN[0] - HIP[0], PIN[1] - HIP[1]])           # pin joint in base frame (x, z)
        K0 = np.array([KNEE[0] - HIP[0], KNEE[1] - HIP[1]])
        I0 = np.array([INNER[0] - HIP[0], INNER[1] - HIP[1]])
        u = I0 - self.P
        self.knee_side = np.sign(u[0] * (K0 - self.P)[1] - u[1] * (K0 - self.P)[0])
        self.psi_par0 = math.atan2(*(K0 - self.P)[::-1])
        self.psi_knl0 = math.atan2(*(I0 - K0)[::-1])

    @staticmethod
    def _ry(t):
        c, s = math.cos(t), math.sin(t)
        return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])

    def update_visuals(self):
        d, m = self.d, self.m
        Rb = d.xmat[self.bid].reshape(3, 3)
        pb = d.xpos[self.bid]
        for s, sy in (("L", 1.0), ("R", -1.0)):
            inner_w = d.xpos[self.shank_id[s]]
            Ib = Rb.T @ (inner_w - pb)
            I = np.array([Ib[0], Ib[2]])
            u = I - self.P
            D = float(np.clip(np.linalg.norm(u), abs(LINK_PAR - LINK_KNEE) + 1e-4, LINK_PAR + LINK_KNEE - 1e-4))
            u = u / (np.linalg.norm(u) + 1e-12)
            a = (LINK_PAR**2 - LINK_KNEE**2 + D**2) / (2 * D)
            hh = math.sqrt(max(LINK_PAR**2 - a * a, 0.0))
            perp = np.array([-u[1], u[0]])
            K = self.P + a * u + hh * perp
            # pick the circle intersection on the same side of line P->I as in the CAD pose
            for cand in (self.P + a * u + hh * perp, self.P + a * u - hh * perp):
                cr = u[0] * (cand - self.P)[1] - u[1] * (cand - self.P)[0]
                if np.sign(cr) == self.knee_side:
                    K = cand
            psi_par = math.atan2(K[1] - self.P[1], K[0] - self.P[0])
            psi_knl = math.atan2(I[1] - K[1], I[0] - K[0])
            for name, pt, th in ((f"par_{s}", self.P, self.psi_par0 - psi_par), (f"knl_{s}", K, self.psi_knl0 - psi_knl)):
                i = self.m.body_mocapid[self.mocap_id[name]]
                d.mocap_pos[i] = pb + Rb @ np.array([pt[0], sy * LEG_Y, pt[1]])
                mujoco.mju_mat2Quat(d.mocap_quat[i], (Rb @ self._ry(th)).flatten())

    def set_legs(self, h):
        hip, knee = self.leg_ik(h)
        for s in "LR":
            self.d.ctrl[self.act[f"hip_{s}"]] = hip
            self.d.ctrl[self.act[f"knee_{s}"]] = knee
        # initial pose
        for s in "LR":
            self.d.qpos[self.m.joint(f"hip_{s}").qposadr[0]] = hip
            self.d.qpos[self.m.joint(f"knee_{s}").qposadr[0]] = knee

    # --------------------------- state estimate ---------------------------
    def state(self):
        R = self.d.xmat[self.bid].reshape(3, 3)
        pitch = math.atan2(-R[2, 0], math.hypot(R[0, 0], R[1, 0]))   # + = leaning forward (heading independent)
        pitch_rate = self.d.qvel[4]                         # body-frame gyro y
        yaw_rate = self.d.qvel[5]                           # body-frame gyro z
        fwd = np.array([R[0, 0], R[1, 0]])
        fwd /= (np.linalg.norm(fwd) + 1e-9)
        v = float(self.d.qvel[0] * fwd[0] + self.d.qvel[1] * fwd[1])   # forward speed
        return pitch, pitch_rate, yaw_rate, v

    # --------------------------- control step -----------------------------
    def step(self, dt):
        pitch, pitch_rate, yaw_rate, v = self.state()
        fallen = abs(pitch) > 0.9
        if fallen:
            self.d.ctrl[self.act["wheel_L"]] = self.d.ctrl[self.act["wheel_R"]] = 0.0
            return pitch, v, True

        # slew-limited leg height
        dh = np.clip(self.h_cmd - self.h_now, -0.15 * dt, 0.15 * dt)
        self.h_now += dh
        hip, knee = self.leg_ik(self.h_now)
        for s in "LR":
            self.d.ctrl[self.act[f"hip_{s}"]] = hip
            self.d.ctrl[self.act[f"knee_{s}"]] = knee

        # 1) speed -> pitch reference (lean into the motion)
        self.pitch_ref = self.pid_vel(self.v_cmd - v, dt)
        # 2) pitch PID -> common wheel torque.  Lean forward (+) -> drive forward (+)
        u = self.pid_pitch(pitch - self.pitch_ref, dt, pitch_rate)
        # 3) yaw PI -> differential torque (left turn = right wheel faster)
        tau_yaw = self.pid_yaw(self.w_cmd - yaw_rate, dt)
        self.d.ctrl[self.act["wheel_L"]] = float(np.clip(u - tau_yaw, -WHEEL_TORQUE_MAX, WHEEL_TORQUE_MAX))
        self.d.ctrl[self.act["wheel_R"]] = float(np.clip(u + tau_yaw, -WHEEL_TORQUE_MAX, WHEEL_TORQUE_MAX))
        return pitch, v, False


# ----------------------------------------------------------------------------
# Runners
# ----------------------------------------------------------------------------
CONTROL_DECIM = 2    # 2 ms physics step * 2 = 250 Hz control


def run_viewer(model, data, ctrl):
    import mujoco.viewer
    ctrl.reset_robot()
    print(__doc__.split("Control architecture")[0])
    with mujoco.viewer.launch_passive(model, data, key_callback=ctrl.key) as v:
        v.cam.distance, v.cam.elevation, v.cam.azimuth = 2.0, -12, 145
        v.cam.lookat[:] = [0, 0, 0.3]
        n = 0
        while v.is_running():
            t0 = time.time()
            if n % CONTROL_DECIM == 0:
                ctrl.step(model.opt.timestep * CONTROL_DECIM)
            mujoco.mj_step(model, data)
            n += 1
            if n % 8 == 0:                                   # ~60 fps sync
                ctrl.update_visuals()
                v.cam.lookat[:2] = data.qpos[:2]             # camera follows the robot
                v.sync()
            dt = model.opt.timestep - (time.time() - t0)
            if dt > 0:
                time.sleep(dt)


def run_headless(model, data, ctrl, seconds=24.0, verbose=True):
    """Scripted self-test: disturbance, forward, back, turn, height change."""
    ctrl.reset_robot()
    # (time, v_cmd, w_cmd, h_cmd)
    script = [(0, 0, 0, H_DEF), (6, 0.6, 0, H_DEF), (10, -0.4, 0, H_DEF), (14, 0, 1.2, H_DEF),
              (18, 0, 0, 0.33), (21, 0, 0, 0.41)]
    dt = model.opt.timestep
    bid = model.body("base").id
    log = []
    si = 0
    n_steps = int(seconds / dt)
    for n in range(n_steps):
        t = n * dt
        while si < len(script) and t >= script[si][0]:
            _, ctrl.v_cmd, ctrl.w_cmd, ctrl.h_cmd = script[si]
            si += 1
        if abs(t - 3.0) < dt / 2:                              # shove the robot
            data.qvel[0] += 0.4
            data.qvel[4] += 0.8
        if n % CONTROL_DECIM == 0:
            pitch, v, fallen = ctrl.step(dt * CONTROL_DECIM)
            if fallen:
                if verbose:
                    print(f"FELL at t={t:.2f}s")
                return False, log
        mujoco.mj_step(model, data)
        if n % 500 == 0:
            R = data.xmat[bid].reshape(3, 3)
            log.append((t, ctrl.v_cmd, ctrl.state()[3], ctrl.w_cmd, data.qvel[5], ctrl.h_now, data.xpos[bid][2],
                        math.degrees(math.atan2(-R[2, 0], math.hypot(R[0, 0], R[1, 0])))))
    if verbose:
        print("  t[s]  v_cmd   v_act  w_cmd  w_act  h_cmd  base_z  pitch[deg]")
        for r in log:
            print("%6.1f %6.2f %7.2f %6.2f %6.2f %6.2f %7.3f %8.2f" % r)
        print("RESULT: stayed upright for", seconds, "s")
    return True, log


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--headless", action="store_true", help="run a scripted self-test without a window")
    args = ap.parse_args()
    model = mujoco.MjModel.from_xml_path(os.path.join(HERE, "..", "model", "robot.xml"))
    data = mujoco.MjData(model)
    ctrl = BalanceController(model, data)
    if args.headless:
        ok, _ = run_headless(model, data, ctrl)
        sys.exit(0 if ok else 1)
    run_viewer(model, data, ctrl)


if __name__ == "__main__":
    main()
