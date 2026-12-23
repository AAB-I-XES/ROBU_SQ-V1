#!/usr/bin/env python3
"""Terrain world: pyramid stairs, sloped mound, rough ground, low blocks and flat areas.   python sim/world.py
Keys: Up/Down speed, Left/Right turn, Enter jump, Home autopilot, End restart, Page Up next robot,
K roller-skate stride on/off (starts on).
--robots N (1-6).  --test runs on autopilot with no window."""
import argparse, math, time
import xml.etree.ElementTree as ET
import mujoco
import numpy as np

import scene
from lqr_control import Robot, DRIVE

RISE, RUN = 0.048, 0.30
ROUTE = [(14.0, 0.0), (14.0, 7.0), (0.0, 7.0), (0.0, 0.0)]        # autopilot lap


def build_world(n=1):
    root = ET.fromstring(scene.build_xml(n, visuals=True)[0])
    wb, assets = root.find("worldbody"), root.find("asset")
    for g in list(wb.findall("geom")):
        wb.remove(g)                                              # drop the single test lane
    for t in assets.findall("texture"):
        if t.get("type") == "skybox":
            t.set("rgb1", "0.80 0.83 0.87"); t.set("rgb2", "0.45 0.48 0.55")
        elif t.get("name") == "grid":
            t.set("rgb1", "0.36 0.37 0.39"); t.set("rgb2", "0.31 0.32 0.34")
    rng = np.random.default_rng(3)
    # group 1 = what the look-ahead sensor sees
    common = dict(contype="1", conaffinity="2", group="1", friction="1 0.005 0.0001", priority="1", solref="0.004 1")

    def fmt(v):
        return " ".join(f"{x:.4f}" for x in v)

    def box(x, y, sx, sy, height, rgb):
        ET.SubElement(wb, "geom", type="box", pos=fmt((x, y, height / 2)), size=fmt((sx, sy, height / 2)),
                      rgba=rgb + " 1", **common)

    ET.SubElement(wb, "geom", type="box", pos="7 3.5 -0.1", size="12 9 0.1", material="grid", **common)

    for i in range(5):                                            # pyramid stairs: 4 steps up every side
        half = 2.0 - i * RUN
        if i < 4:
            box(5, 0, half, half, (i + 1) * RISE, f"{0.25 + 0.05 * i:.2f} {0.45 + 0.07 * i:.2f} 0.75")

    top, outer, inner = 0.17, 2.0, 0.8                            # sloped mound (about 8 degrees)
    verts = [(sx * h, sy * h, z) for h, z in ((outer, -0.01), (inner, top)) for sx in (-1, 1) for sy in (-1, 1)]
    ET.SubElement(assets, "mesh", name="mound", vertex=fmt(v for p in verts for v in p))
    ET.SubElement(wb, "geom", type="mesh", mesh="mound", pos="11 0 0", rgba="0.45 0.68 0.45 1", **common)

    for x in np.arange(9.5, 12.5, 0.2):                           # rough terrain
        for y in np.arange(5.5, 8.5, 0.2):
            box(x, y, 0.095, 0.095, rng.uniform(0.002, 0.016), "0.72 0.55 0.35")
    for x in np.arange(3.5, 6.6, 0.5):                            # scattered low blocks
        for y in np.arange(5.5, 8.6, 0.5):
            box(x + rng.uniform(-0.08, 0.08), y + rng.uniform(-0.08, 0.08), 0.14, 0.14,
                rng.uniform(0.005, 0.022), "0.70 0.42 0.40")

    m = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    return m, mujoco.MjData(m), [scene._ids(m, i) for i in range(n)]


# start poses on flat ground around the loop: x, y, heading, first waypoint
STARTS = [(0.6, 0.0, 0.0, 0), (8.0, 0.0, 0.0, 0), (14.0, 2.5, 1.571, 1),
          (13.0, 7.0, 3.142, 2), (8.0, 7.0, 3.142, 2), (0.0, 4.5, -1.571, 3)]


class Unit:
    """One robot: controller, linkage animation and autopilot state."""

    def __init__(self, m, d, r, start):
        self.m, self.d, self.r, self.start = m, d, r, start
        self.bot, self.links = Robot(m, d, r, skate=True), scene.LinkAnimator(m, d, r)
        self.passed = self.hops = self.falls = 0

    def reset(self):
        d, r = self.d, self.r
        x, y, yaw, self.wp = self.start
        a, v = r.qpos_root, r.qvel_root
        d.qpos[a:a + 7] = (x, y, scene.BASE_Z0 + 0.001, math.cos(yaw / 2), 0, 0, math.sin(yaw / 2))
        d.qvel[v:v + 6] = 0
        for s in "LR":
            hip, knee = scene.leg_ik(0.385)
            for k, q in (("hip", hip), ("knee", knee), ("wheel", 0.0)):
                d.qpos[r.q_adr[f"{k}_{s}"]], d.qvel[r.v_adr[f"{k}_{s}"]] = q, 0.0
        self.bot.reset()
        self.auto, self.v, self.w = True, 0.0, 0.0


class World:
    def __init__(self, n=6):
        self.m, self.d, ids = build_world(n)
        self.units = [Unit(self.m, self.d, r, STARTS[i]) for i, r in enumerate(ids)]
        self.sel = 0                                              # robot driven by the keyboard
        self.reset()

    def reset(self):
        mujoco.mj_resetData(self.m, self.d)
        for u in self.units:
            u.reset()
        mujoco.mj_forward(self.m, self.d)

    def ground(self, x, y):
        """Downward ray that only sees terrain: stands in for a distance sensor."""
        mask = np.array([0, 1, 0, 0, 0, 0], np.uint8)
        z, hit = 2.0, np.zeros(1, np.int32)
        for _ in range(40):                                        # pass through robot parts
            dist = mujoco.mj_ray(self.m, self.d, np.array([x, y, z]), np.array([0.0, 0.0, -1.0]), mask, 1, -1, hit)
            if dist < 0:
                break
            z -= dist
            if self.m.geom_bodyid[hit[0]] == 0:                    # world geometry
                return z
            z -= 0.001
        return 0.0

    def control(self, u):
        d, r, bot = self.d, u.r, u.bot
        x, y = d.qpos[r.qpos_root], d.qpos[r.qpos_root + 1]
        R = d.xmat[r.base]
        yaw = math.atan2(R[3], R[0])
        if u.auto:
            tx, ty = ROUTE[u.wp]
            if math.hypot(tx - x, ty - y) < 0.35:
                u.wp = (u.wp + 1) % len(ROUTE)
                u.passed += 1                             # corners reached
                tx, ty = ROUTE[u.wp]
            err = (math.atan2(ty - y, tx - x) - yaw + math.pi) % (2 * math.pi) - math.pi
            v, w = 0.5 * max(0.3, math.cos(min(abs(err), 1.5))), float(np.clip(2.0 * err, -1.2, 1.2))
        else:
            v, w = u.v, u.w
        cx, cy, here = math.cos(yaw), math.sin(yaw), self.ground(x, y)      # feet together if a step is coming
        bot.glide = bot.skate and any(self.ground(x + k * cx, y + k * cy) - here > 0.03 for k in (0.3, 0.6, 0.9, 1.2))
        if bot.mode == DRIVE and v > 0.2 and bot.grounded():
            rise = self.ground(x + 0.15 * math.cos(yaw), y + 0.15 * math.sin(yaw)) - self.ground(x, y)
            if 0.03 < rise < 0.075:
                bot.jump(); u.hops += 1
        bot.step(v, w_cmd=w)

    def step(self):
        for u in self.units:
            self.control(u)
        mujoco.mj_step(self.m, self.d)
        for u in self.units:
            if self.d.xmat[u.r.base][8] < math.cos(0.9):           # fell: put only this robot back
                u.falls += 1
                u.reset(); mujoco.mj_forward(self.m, self.d)

    def key(self, k):
        u = self.units[self.sel]
        if k in (265, 264):
            u.auto, u.v = False, float(np.clip(u.v + (0.2 if k == 265 else -0.2), -0.4, 0.8))
        elif k in (263, 262):
            u.auto, u.w = False, float(np.clip(u.w + (0.4 if k == 263 else -0.4), -1.2, 1.2))
        elif k == 257:
            u.bot.jump()
        elif k == 75:                                             # K: skating on/off
            u.bot.skate = not u.bot.skate
        elif k == 268:
            u.auto = True
        elif k == 269:
            self.reset()
        elif k == 266:                                            # Page Up: next robot
            u.auto = True
            self.sel = (self.sel + 1) % len(self.units)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--robots", type=int, default=6, choices=range(1, 7))
    ap.add_argument("--no-skate", action="store_true")
    ap.add_argument("--test", action="store_true"); ap.add_argument("--seconds", type=float, default=160)
    a = ap.parse_args()
    world = World(a.robots)
    for u in world.units:
        u.bot.skate = not a.no_skate
    dt = world.m.opt.timestep
    if a.test:
        wall = time.time()
        for i in range(int(a.seconds / dt)):
            world.step()
            if i % 5000 == 4999:
                print(f"t {(i + 1) * dt:4.0f} s  corners {[u.passed for u in world.units]}  falls {[u.falls for u in world.units]}"
                      f"  speed {(i + 1) * dt / (time.time() - wall):.2f}x real time", flush=True)
            if all(u.passed >= 5 for u in world.units):           # 5 corners = more than one full lap
                break
        print(f"robots with a full lap: {sum(u.passed >= 5 for u in world.units)}/{a.robots} | falls: {sum(u.falls for u in world.units)}"
              f" | hops: {sum(u.hops for u in world.units)}")
    else:
        from mujoco import viewer as mjv
        with mjv.launch_passive(world.m, world.d, key_callback=world.key) as vw:
            vw.cam.lookat[:] = (7.0, 3.5, 0.0)
            vw.cam.distance, vw.cam.azimuth, vw.cam.elevation = 17.0, 90, -40
            while vw.is_running():
                t0 = time.perf_counter()
                with vw.lock():
                    for _ in range(16):
                        world.step()
                    for u in world.units:
                        u.links.update()
                vw.sync()
                time.sleep(max(0.0, 16 * dt - (time.perf_counter() - t0)))
