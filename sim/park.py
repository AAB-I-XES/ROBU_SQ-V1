#!/usr/bin/env python3
"""Obstacle tour: all terrain sections joined into one course, driven in a single run.
python sim/park.py            (macOS: mjpython)
Keys: Up/Down speed, Left/Right turn, Enter jump, Home autopilot, End restart the tour,
Page Up / Page Down skip to next / previous section, K skating on/off (starts off).
--lane N starts at section N.  --level 0.5 easier, 1.5 harder.  --test runs the tour with no window."""
import argparse, math, time
import xml.etree.ElementTree as ET
import mujoco
import numpy as np

import scene
from lqr_control import Robot, DRIVE

WIDTH, LENGTH = 2.4, 6.0        # course width and section length [m]; obstacles lie between 1.5 and 4.5 of each
LANES = ["flat", "speed bumps", "rough ground", "gravel blocks", "waves", "ramp", "stairs up and down",
         "single steps", "ice", "one-sided bumps", "slalom poles", "loose boxes", "seesaw", "moving barriers", "bridge"]


def build(level=1.0):
    root = ET.fromstring(scene.build_xml(1, visuals=True)[0])
    wb = root.find("worldbody")
    for g in list(wb.findall("geom")):
        wb.remove(g)
    rng = np.random.default_rng(3)
    static = dict(contype="1", conaffinity="2", group="1", priority="1", solref="0.004 1")
    loose = dict(contype="3", conaffinity="3", group="1", friction="0.8 0.01 0.001")
    f = lambda *v: " ".join(f"{x:.4f}" for x in v)

    ox = 0.0                                                  # start of the section being built

    def geom(parent, pos, size, rgb, kind="box", mu=1.0, euler=None, **kw):
        a = dict(static, type=kind, pos=f(pos[0] + ox, pos[1], pos[2]), size=f(*size), rgba=rgb + " 1", friction=f(mu, 0.005, 0.0001))
        if euler:
            a["euler"] = f(*euler)
        a.update(kw)
        ET.SubElement(parent, "geom", a)

    def box(x, y, sx, sy, h, rgb, **kw):                      # box standing on the floor, total height h
        geom(wb, (x, y, h / 2), (sx, sy, h / 2), rgb, **kw)

    for i, name in enumerate(LANES):
        y, ox = 0.0, i * LENGTH
        geom(wb, (LENGTH / 2, y, -0.1), (LENGTH / 2, WIDTH / 2, 0.1), "0.30 0.31 0.34" if i % 2 else "0.36 0.37 0.40")
        if name == "speed bumps":
            for k in range(6):
                geom(wb, (1.6 + 0.5 * k, y, 0.0), (0.025 * level, 0.6), "0.95 0.75 0.1", "cylinder", euler=(90, 0, 0))
        elif name == "rough ground":
            for x in np.arange(1.5, 4.5, 0.2):
                for dy in np.arange(-0.5, 0.6, 0.2):
                    box(x, y + dy, 0.095, 0.095, rng.uniform(0.002, 0.018) * level, "0.72 0.55 0.35")
        elif name == "gravel blocks":
            for x in np.arange(1.5, 4.5, 0.13):
                for dy in np.arange(-0.45, 0.5, 0.13):
                    box(x + rng.uniform(-0.03, 0.03), y + dy, 0.035, 0.035, rng.uniform(0.003, 0.014) * level, "0.55 0.52 0.48")
        elif name == "waves":
            for k in range(5):                                 # buried cylinders make smooth humps
                geom(wb, (1.8 + 0.55 * k, y, -0.17 + 0.03 * level), (0.17, 0.6), "0.3 0.65 0.7", "cylinder", euler=(90, 0, 0))
        elif name in ("ramp", "bridge"):
            h = (0.22 if name == "ramp" else 0.15) * level
            run, th, w = 1.0, 0.02, 0.6 if name == "ramp" else 0.38
            ang, ln = math.degrees(math.atan(h / run)), math.hypot(run, h)
            for x, sign in ((2.0, -1), (4.0, 1)):              # up, then down
                geom(wb, (x, y, h / 2 - th), (ln / 2, w, th), "0.45 0.68 0.45", euler=(0, sign * ang, 0))
            geom(wb, (3.0, y, h - th), (0.5, w, th), "0.45 0.68 0.45")
        elif name == "stairs up and down":
            for k in range(3):
                for x in (1.6 + 0.3 * k, 4.4 - 0.3 * k):
                    box(x, y, 0.15, 0.6, (k + 1) * 0.045 * level, "0.35 0.5 0.8")
            box(3.0, y, 0.55, 0.6, 3 * 0.045 * level, "0.35 0.5 0.8")
        elif name == "single steps":
            for x, h in ((1.8, 0.035), (3.0, 0.050), (4.2, 0.065)):
                box(x, y, 0.25, 0.6, h * level, "0.6 0.45 0.75")
        elif name == "ice":
            box(3.0, y, 1.5, 0.6, 0.004, "0.75 0.9 1.0", mu=0.12 / max(level, 0.1))
        elif name == "one-sided bumps":
            for k in range(4):
                geom(wb, (1.7 + 0.8 * k, y + (0.3 if k % 2 == 0 else -0.3), 0.0), (0.035 * level, 0.28),
                     "0.9 0.5 0.2", "cylinder", euler=(90, 0, 0))
        elif name == "slalom poles":
            for k in range(4):
                geom(wb, (1.8 + 1.2 * k, y, 0.25), (0.04, 0.25), "0.85 0.2 0.2", "cylinder")
        elif name == "loose boxes":
            for k in range(9):
                b = ET.SubElement(wb, "body", name=f"loose{k}",
                                  pos=f(ox + 1.8 + 0.3 * k, y + rng.uniform(-0.25, 0.25), 0.04))
                ET.SubElement(b, "freejoint")
                ET.SubElement(b, "geom", dict(loose, type="box", size="0.05 0.05 0.035", mass=f(0.08 * level),
                                              rgba="0.8 0.6 0.35 1"))
        elif name == "seesaw":
            box(3.0, y, 0.04, 0.55, 0.05, "0.2 0.2 0.2")
            b = ET.SubElement(wb, "body", name="seesaw", pos=f(ox + 3.0, y, 0.066))
            ET.SubElement(b, "joint", type="hinge", axis="0 1 0", damping="4",
                          range=f(-math.degrees(math.asin(0.066 / 1.0)), math.degrees(math.asin(0.066 / 1.0))))
            ET.SubElement(b, "geom", dict(loose, type="box", size="1.0 0.5 0.012", mass="3", rgba="0.7 0.55 0.3 1",
                                          contype="2", conaffinity="2"))
        elif name == "moving barriers":
            for k in range(3):
                b = ET.SubElement(wb, "body", name=f"mover{k}", mocap="true", pos=f(ox + 2.0 + 1.1 * k, y, 0.15))
                ET.SubElement(b, "geom", dict(static, type="box", size="0.05 0.18 0.15", rgba="0.9 0.2 0.5 1"))
    ox = 0.0                                                  # short pad behind the start and after the end
    for x in (-0.5, len(LANES) * LENGTH + 1.0):
        geom(wb, (x, 0.0, -0.1), (0.5 if x < 0 else 1.0, WIDTH / 2, 0.1), "0.2 0.6 0.3")
    m = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    return m, mujoco.MjData(m), scene._ids(m, 0)


class Park:
    def __init__(self, level=1.0, lane=0):
        self.m, self.d, self.r = build(level)
        self.bot = Robot(self.m, self.d, self.r)
        self.links = scene.LinkAnimator(self.m, self.d, self.r)
        self.movers = [self.m.body_mocapid[self.m.body(f"mover{k}").id] for k in range(3)]
        self.lane, self.auto, self.v, self.w = lane, True, 0.0, 0.0
        self.reset()

    def reset(self):
        mujoco.mj_resetData(self.m, self.d)
        self.place()

    def place(self):
        """Put the robot at the start of the current lane; obstacles stay as they are."""
        d, r, a, v = self.d, self.r, self.r.qpos_root, self.r.qvel_root
        d.qpos[a:a + 7] = (self.lane * LENGTH + 0.3, 0.0, scene.BASE_Z0 + 0.001, 1, 0, 0, 0)
        d.qvel[v:v + 6] = 0
        hip, knee = scene.leg_ik(0.385)
        for s in "LR":
            for k, q in (("hip", hip), ("knee", knee), ("wheel", 0.0)):
                d.qpos[r.q_adr[f"{k}_{s}"]], d.qvel[r.v_adr[f"{k}_{s}"]] = q, 0.0
        self.bot.reset()
        self.hold, self.hold_lane = 0.0, -1
        self.go = set()                                          # barriers already committed to
        mujoco.mj_forward(self.m, d)

    def ground(self, x, y):
        """Downward ray that only sees fixed terrain (stands in for a distance sensor)."""
        mask, z, hit = np.array([0, 1, 0, 0, 0, 0], np.uint8), 1.5, np.zeros(1, np.int32)
        for _ in range(40):
            dist = mujoco.mj_ray(self.m, self.d, np.array([x, y, z]), np.array([0.0, 0.0, -1.0]), mask, 1, -1, hit)
            if dist < 0:
                break
            z -= dist
            if self.m.geom_bodyid[hit[0]] == 0:
                return z
            z -= 0.001
        return 0.0

    def step(self):
        d, r, bot, t = self.d, self.r, self.bot, self.d.time
        for k, i in enumerate(self.movers):
            d.mocap_pos[i][1] = 0.7 * math.sin(0.7 * t + 2.1 * k)
        x, y = d.qpos[r.qpos_root], d.qpos[r.qpos_root + 1]
        R = d.xmat[r.base]
        yaw = math.atan2(R[3], R[0])
        self.lane = int(np.clip(x // LENGTH, 0, len(LANES) - 1))    # section the robot is in now
        name, y0 = LANES[self.lane], 0.0
        lx = x - self.lane * LENGTH                              # distance into the section
        v, w = self.v, self.w
        if self.auto:
            v, w = (0.5 if x < len(LANES) * LENGTH + 0.6 else 0.0), None
            if name == "slalom poles" and 0.3 < lx < 5.2:        # weave: aim left/right of each pole in turn
                target = y0 + 0.36 * math.sin(math.pi * (min(lx + 0.3, 5.4) - 1.2) / 1.2)
                aim = math.atan2(target - y, 0.25)
                v, w = 0.35, float(np.clip(2.5 * (aim - yaw), -0.9, 0.9))   # slow, gentle weave
            if self.hold_lane != self.lane:
                self.hold_lane, self.hold = self.lane, 0.0
            if name in ("stairs up and down", "bridge") and 0.5 < lx < 0.8 and self.hold < 2.5:
                v, self.hold = 0.0, self.hold + self.m.opt.timestep   # stop and settle first
            if name == "moving barriers":                       # stop short, go only when the gap stays open
                for k, i in enumerate(self.movers):
                    ahead = d.mocap_pos[i][0] - x
                    if 0.4 < ahead < 0.65 and k not in self.go:
                        if all(abs(0.7 * math.sin(0.7 * (t + tau) + 2.1 * k)) > 0.4 for tau in np.arange(0, 2.4, 0.1)):
                            self.go.add(k)
                        else:
                            v = 0.0
        if bot.mode == DRIVE and v > 0.2 and bot.grounded():
            rise = self.ground(x + 0.15 * math.cos(yaw), y + 0.15 * math.sin(yaw)) - self.ground(x, y)
            if 0.03 < rise < 0.08:
                bot.jump()
        bot.step(v, y_ref=y0, w_cmd=w)
        mujoco.mj_step(self.m, d)

    def fallen(self):
        return self.d.xmat[self.r.base][8] < math.cos(0.9) or self.d.xpos[self.r.base][2] < 0.15

    def key(self, k):
        if k in (265, 264):
            self.auto, self.v = False, float(np.clip(self.v + (0.2 if k == 265 else -0.2), -0.4, 0.8))
        elif k in (263, 262):
            self.auto, self.w = False, float(np.clip(self.w + (0.4 if k == 263 else -0.4), -1.2, 1.2))
        elif k == 257:
            self.bot.jump()
        elif k == 75:
            self.bot.skate = not self.bot.skate
        elif k == 268:
            self.auto = True
        elif k == 269:
            self.reset()
        elif k in (266, 267):
            self.lane = (self.lane + (1 if k == 266 else -1)) % len(LANES)
            self.auto, self.v, self.w = True, 0.0, 0.0
            self.place()
            print(f"section {self.lane + 1}: {LANES[self.lane]}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--lane", type=int, default=1, choices=range(1, len(LANES) + 1))
    ap.add_argument("--level", type=float, default=1.0)
    ap.add_argument("--test", action="store_true")
    a = ap.parse_args()
    park = Park(a.level, a.lane - 1)
    dt = park.m.opt.timestep
    if a.test:
        falls, seen, end = 0, -1, len(LANES) * LENGTH + 0.3
        while park.d.time < 400 and falls < 20:
            park.step()
            if park.lane > seen:
                seen = park.lane
                print(f"t {park.d.time:5.1f} s  entered {seen + 1:2d} {LANES[seen]}", flush=True)
            if park.fallen():
                falls += 1
                print(f"  fell in {LANES[park.lane]}", flush=True)
                park.place()
            if park.d.qpos[park.r.qpos_root] > end:
                break
        done = park.d.qpos[park.r.qpos_root] > end
        print(f"{'TOUR COMPLETE' if done else 'tour not finished'} | {park.d.time:.0f} s simulated | falls: {falls}")
    else:
        from mujoco import viewer as mjv
        with mjv.launch_passive(park.m, park.d, key_callback=park.key) as vw:
            vw.cam.distance, vw.cam.azimuth, vw.cam.elevation = 3.5, 60, -25
            while vw.is_running():
                t0 = time.perf_counter()
                with vw.lock():
                    for _ in range(8):
                        park.step()
                    if park.fallen():
                        park.place()
                    park.links.update()
                    vw.cam.lookat[:] = park.d.xpos[park.r.base]
                vw.sync()
                time.sleep(max(0.0, 8 * dt - (time.perf_counter() - t0)))
