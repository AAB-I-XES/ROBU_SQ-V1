#!/usr/bin/env python3
"""One wheel drives over a raised strip: independent legs vs legs moved together.   python sim/test_balance.py [--view]"""
import argparse, math, time
import xml.etree.ElementTree as ET
import mujoco
import numpy as np

import scene
from baseline import PID
from lqr_control import Robot


def make(height):
    root = ET.fromstring(scene.build_xml(1)[0])
    wb = root.find("worldbody")
    for g in list(wb.findall("geom")):
        wb.remove(g)

    def box(pos, size, rgb):
        ET.SubElement(wb, "geom", type="box", pos=pos, size=size, rgba=rgb + " 1", contype="1", conaffinity="2",
                      friction="1 0.005 0.0001", priority="1", solref="0.004 1")

    box("4 0 -0.1", "5 1 0.1", "0.25 0.27 0.3")
    for x0, side in ((1.6, 1), (3.4, -1)):                  # strip under the left wheel, then under the right
        for i in range(4):                                  # short ramp up, so it is a bump and not a wall
            h = height * (i + 1) / 4
            box(f"{x0 + 0.08 * i + 0.04} {side * 0.3} {h / 2}", f"0.04 0.28 {h / 2}", "0.8 0.6 0.3")
        box(f"{x0 + 0.72} {side * 0.3} {height / 2}", f"0.4 0.28 {height / 2}", "0.8 0.6 0.3")
    m = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    return m, mujoco.MjData(m), scene._ids(m, 0)


def run(height, independent, view=False):
    m, d, r = make(height)
    bot, links = Robot(m, d, r), scene.LinkAnimator(m, d, r)
    if not independent:
        bot.roll = PID(0.0)
    d.qpos[r.qpos_root:r.qpos_root + 2] = (0.6, 0.0)
    for s in "LR":
        hip, knee = scene.leg_ik(0.385)
        d.qpos[r.q_adr[f"hip_{s}"]], d.qpos[r.q_adr[f"knee_{s}"]] = hip, knee
    mujoco.mj_forward(m, d)
    worst, fell = 0.0, False
    vw = None
    if view:
        from mujoco import viewer as mjv
        vw = mjv.launch_passive(m, d)
    for i in range(int(10.0 / m.opt.timestep)):
        t0 = time.perf_counter()
        bot.step(0.5)
        mujoco.mj_step(m, d)
        R = d.xmat[r.base]
        worst = max(worst, abs(math.degrees(math.atan2(R[7], R[8]))))
        fell |= R[8] < math.cos(0.8)
        if vw and i % 8 == 0:
            links.update(); vw.sync(); time.sleep(max(0.0, 8 * m.opt.timestep - (time.perf_counter() - t0)))
    return worst, fell


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__); ap.add_argument("--view", action="store_true")
    a = ap.parse_args()
    if a.view:
        run(0.04, True, view=True)
    else:
        for h in (0.02, 0.04, 0.06):
            for ind in (False, True):
                worst, fell = run(h, ind)
                print(f"{h * 100:.0f} cm strip, {'independent' if ind else 'together   '}: worst body lean "
                      f"{worst:4.1f} deg{'  FELL' if fell else ''}", flush=True)
