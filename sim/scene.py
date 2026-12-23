"""Builds a MuJoCo scene with N wheel-legged robots, each in its own terrain lane.

Starting point is the CAD-derived ``model/robot.xml``. This module rewrites it into the "v6" robot:

  * the visual cross-rod between the two wheels is removed: every leg (hip, knee, wheel) is fully independent,
  * leg collision capsules + hub, so legs and wheels really hit stair edges (no self / robot-robot contacts),
  * realistic motors: torque limits, joint friction, back-EMF-like damping, rotor (armature) inertia,
  * stiff-but-soft contacts tuned for landings, terrain friction that actually overrides the tire,
  * names prefixed ``r{i}_`` so any number of robots share one model; one terrain ``Course`` per lane.

``visuals=False`` drops all CAD meshes (3-5x faster; use it for training). ``visuals=True`` keeps them for viewing.
"""
from __future__ import annotations

import copy
import math
import os
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field

import mujoco
import numpy as np

from terrain import Course, CourseSpec

HERE = os.path.dirname(os.path.abspath(__file__))
MODEL_DIR = os.path.abspath(os.path.join(HERE, "..", "model"))

# ---------------------------------------------------------------- robot geometry (metres, from the CAD)
HIP, INNER, HUB, PIN, KNEE = (0.013, 0.445), (-0.141, 0.257), (0.0, 0.06), (-0.094, 0.505), (-0.171, 0.302)
LEG_Y = 0.11
WHEEL_R = 0.06
L_THIGH = math.hypot(INNER[0] - HIP[0], INNER[1] - HIP[1])
L_SHANK = math.hypot(HUB[0] - INNER[0], HUB[1] - INNER[1])
TX = HUB[0] - HIP[0]
H_DEF = HIP[1] - HUB[1]                 # 0.385 default hip-to-axle height
H_MIN, H_MAX = 0.20, 0.47               # reachable range used for jumping (crouch .. almost straight leg)
LINK_PAR = math.hypot(KNEE[0] - PIN[0], KNEE[1] - PIN[1])
LINK_KNEE = math.hypot(INNER[0] - KNEE[0], INNER[1] - KNEE[1])
BASE_Z0 = HIP[1]                        # base origin height when the wheels touch flat ground at H_DEF (+axle 0.06)

# ---------------------------------------------------------------- realistic actuator model
MOTOR = dict(
    leg_kp=180.0, leg_kv=6.0,           # joint PD of the drive [N*m/rad], [N*m*s/rad]
    leg_peak=24.0,                      # peak joint torque  (6:1 QDD BLDC class, ~Unitree GO-M8010)
    leg_friction=0.10, leg_damping=0.4, leg_armature=0.012,     # gearbox friction, viscous/back-EMF, rotor inertia
    wheel_peak=4.0, wheel_damping=0.01, wheel_armature=0.001, wheel_friction=0.005,
)


def leg_ik(h, dx=0.0):
    """Hip-to-axle height -> (hip, knee) joint angles (planar 2-link IK, knee bends backward).
    dx moves the wheel forward (+) or back (-) of its normal place, used by the skating stride."""
    h = float(np.clip(h, H_MIN, H_MAX))
    tz = -h
    tx = TX + dx
    D = math.hypot(tx, tz)
    gamma = math.atan2(-tx, -tz)
    delta = math.acos(np.clip((L_THIGH**2 + D**2 - L_SHANK**2) / (2 * L_THIGH * D), -1, 1))
    eps = math.acos(np.clip((L_SHANK**2 + D**2 - L_THIGH**2) / (2 * L_SHANK * D), -1, 1))
    alpha, beta = gamma + delta, gamma - eps
    return alpha, beta - alpha


# ---------------------------------------------------------------- XML rewriting
def _prefix_names(elem, prefix):
    for e in elem.iter():
        if "name" in e.attrib:
            e.set("name", prefix + e.get("name"))


def _strip_meshes(elem):
    for parent in list(elem.iter()):
        for ch in list(parent):
            if ch.tag == "geom" and ch.get("mesh"):
                parent.remove(ch)


def _fix_robot_body(base, visuals):
    """Apply the v6 physical changes to a *copy* of the base body subtree (names still un-prefixed)."""
    # 1) independent legs: delete the cross rod that tied the two legs together
    for parent in list(base.iter()):
        for ch in list(parent):
            if ch.tag == "geom" and ch.get("mesh", "").startswith(("cross_rod", "tie_rod")):   # parts drawn across both legs
                parent.remove(ch)
    # 2) collision filtering: robot = contype 2 / conaffinity 1; terrain = contype 1 / conaffinity 2
    for g in base.iter("geom"):
        if not g.get("mesh"):                       # physics geoms only (meshes stay visual: contype 0)
            g.set("contype", "2")
            g.set("conaffinity", "1")
    M = MOTOR
    for side, sy in (("L", 1), ("R", -1)):
        thigh = base.find(f".//body[@name='thigh_{side}']")
        shank = base.find(f".//body[@name='shank_{side}']")
        wheel = base.find(f".//body[@name='wheel_{side}']")
        # leg collision capsules
        ET.SubElement(thigh, "geom", name=f"thigh_col_{side}", type="capsule", fromto=f"0 0 0 0 0 {-L_THIGH:.4f}",
                      size="0.016", rgba="0 0 0 0", group="3", contype="2", conaffinity="1", friction="0.8 0.005 0.0001")
        ET.SubElement(shank, "geom", name=f"shank_col_{side}", type="capsule",
                      fromto=f"0 0 0 0 {sy*0.034:.4f} {-L_SHANK:.4f}",
                      size="0.015", rgba="0 0 0 0", group="3", contype="2", conaffinity="1", friction="0.8 0.005 0.0001")
        # joints: friction, damping, rotor inertia, stops
        for jn, kind in ((f"hip_{side}", "leg"), (f"knee_{side}", "leg"), (f"wheel_{side}", "wheel")):
            j = base.find(f".//joint[@name='{jn}']")
            if kind == "leg":
                j.set("damping", str(M["leg_damping"])); j.set("armature", str(M["leg_armature"]))
                j.set("frictionloss", str(M["leg_friction"]))
            else:
                j.set("damping", str(M["wheel_damping"])); j.set("armature", str(M["wheel_armature"]))
                j.set("frictionloss", str(M["wheel_friction"]))
        # tire: rubber, contact softness tuned for landings
        tire = wheel.find(f"geom[@name='tire_{side}']")
        tire.set("solref", "0.004 1"); tire.set("solimp", "0.95 0.99 0.001")
    # the hip joint now needs to swing the extended leg: widen the knee/hip ranges slightly
    for side in "LR":
        base.find(f".//joint[@name='hip_{side}']").set("range", "-80 90")
        base.find(f".//joint[@name='knee_{side}']").set("range", "-160 0")
    if not visuals:
        _strip_meshes(base)


@dataclass
class RobotIds:
    """Index bundle for one robot inside a (possibly multi-robot) model."""
    i: int
    prefix: str
    base: int
    qpos_root: int
    qvel_root: int
    q_adr: dict        # joint name -> qpos address   (hip_L, knee_L, wheel_L, hip_R, ...)
    v_adr: dict        # joint name -> qvel address
    act: dict          # actuator name -> id
    gyro: int
    accel: int
    quat: int
    base_geoms: list = field(default_factory=list)
    wheel_geoms: list = field(default_factory=list)
    leg_geoms: list = field(default_factory=list)
    mocap: dict = field(default_factory=dict)


def _ids(model, i):
    p = f"r{i}_"
    nm = lambda t, n: mujoco.mj_name2id(model, t, p + n)
    O = mujoco.mjtObj
    jn = [f"{k}_{s}" for k in ("hip", "knee", "wheel") for s in "LR"]
    j = {n: model.joint(p + n) for n in jn}
    root = model.joint(p + "root")
    s = model.sensor
    rid = RobotIds(
        i=i, prefix=p, base=nm(O.mjOBJ_BODY, "base"),
        qpos_root=int(root.qposadr[0]), qvel_root=int(root.dofadr[0]),
        q_adr={n: int(j[n].qposadr[0]) for n in jn}, v_adr={n: int(j[n].dofadr[0]) for n in jn},
        act={n: nm(O.mjOBJ_ACTUATOR, n) for n in jn},
        gyro=int(s(p + "gyro").adr[0]), accel=int(s(p + "accel").adr[0]), quat=int(s(p + "quat").adr[0]),
    )
    rid.base_geoms = [nm(O.mjOBJ_GEOM, "chassis_col"), nm(O.mjOBJ_GEOM, "upper_col")]
    rid.wheel_geoms = [nm(O.mjOBJ_GEOM, "tire_L"), nm(O.mjOBJ_GEOM, "tire_R")]
    rid.leg_geoms = [nm(O.mjOBJ_GEOM, f"{k}_col_{s}") for k in ("thigh", "shank") for s in "LR"]
    for n in ("par_L", "knl_L", "par_R", "knl_R"):
        b = nm(O.mjOBJ_BODY, n)
        if b >= 0:
            rid.mocap[n] = int(model.body_mocapid[b])
    return rid


def build_xml(n_robots=1, spec: CourseSpec | None = None, visuals=True, lane_gap=0.6, seed=0,
              timestep=0.002):
    src = ET.parse(os.path.join(MODEL_DIR, "robot.xml")).getroot()
    asset, world = src.find("asset"), src.find("worldbody")
    base_t = world.find("body[@name='base']")
    mocaps_t = [b for b in world.findall("body") if b.get("mocap")]
    spec = spec or CourseSpec()

    base_t = copy.deepcopy(base_t)
    _fix_robot_body(base_t, visuals)

    asset_xml = []
    for a in asset:
        if a.tag != "mesh" or not visuals or a.get("name") == "cross_rod":    # textures are defined below
            continue
        asset_xml.append("    " + ET.tostring(a, encoding="unicode").strip())
    courses, robots_xml, mocap_xml, act_xml, sens_xml, terr_xml = [], [], [], [], [], []
    pitch = spec.lane_width + lane_gap
    M = MOTOR
    for i in range(n_robots):
        y0 = (i - (n_robots - 1) / 2) * pitch
        c = Course(spec, origin=(0.0, y0), prefix=f"t{i}_", seed=seed * 1000 + i)
        courses.append(c)
        terr_xml.append(c.to_xml())
        px, py = c.spawn_xy()
        b = copy.deepcopy(base_t)
        _prefix_names(b, f"r{i}_")
        b.set("pos", f"{px:.4f} {py:.4f} {BASE_Z0 + 0.001:.4f}")
        robots_xml.append("    " + ET.tostring(b, encoding="unicode").strip())
        if visuals:
            for m in mocaps_t:
                mm = copy.deepcopy(m)
                _prefix_names(mm, f"r{i}_")
                robots_xml.append("    " + ET.tostring(mm, encoding="unicode").strip())
        p = f"r{i}_"
        for s in "LR":
            for k in ("hip", "knee"):
                act_xml.append(f'    <position name="{p}{k}_{s}" joint="{p}{k}_{s}" kp="{M["leg_kp"]}" kv="{M["leg_kv"]}" '
                               f'forcerange="-{M["leg_peak"]} {M["leg_peak"]}"/>')
            act_xml.append(f'    <motor name="{p}wheel_{s}" joint="{p}wheel_{s}" gear="1" '
                           f'ctrlrange="-{M["wheel_peak"]} {M["wheel_peak"]}"/>')
        sens_xml += [f'    <gyro name="{p}gyro" site="{p}imu"/>',
                     f'    <accelerometer name="{p}accel" site="{p}imu"/>',
                     f'    <framequat name="{p}quat" objtype="site" objname="{p}imu"/>']

    cx = (courses[0].length) / 2
    xml = f"""<mujoco model="wheeled_biped_v6_scene">
  <compiler angle="degree" meshdir="{os.path.join(MODEL_DIR, 'meshes')}" autolimits="true" inertiafromgeom="auto"/>
  <option timestep="{timestep}" gravity="0 0 -9.81" integrator="implicitfast"/>
  <visual>
    <global offwidth="1280" offheight="720"/>
    <headlight ambient="0.45 0.45 0.45" diffuse="0.6 0.6 0.6"/>
    <quality shadowsize="4096"/>
  </visual>
  <asset>
    <texture name="grid" type="2d" builtin="checker" rgb1="0.18 0.20 0.24" rgb2="0.12 0.13 0.16" width="512" height="512"/>
    <material name="grid" texture="grid" texrepeat="12 12" reflectance="0.15"/>
    <texture type="skybox" builtin="gradient" rgb1="0.15 0.2 0.3" rgb2="0.02 0.02 0.04" width="256" height="256"/>
{chr(10).join(asset_xml)}
  </asset>
  <worldbody>
    <light pos="{cx:.1f} 0 6" dir="0 0 -1" diffuse="0.8 0.8 0.8" castshadow="true"/>
    <geom name="abyss" type="plane" pos="0 0 -3" size="60 60 0.1" material="grid" contype="1" conaffinity="2"/>
{chr(10).join(terr_xml)}
{chr(10).join(robots_xml)}
  </worldbody>
  <actuator>
{chr(10).join(act_xml)}
  </actuator>
  <sensor>
{chr(10).join(sens_xml)}
  </sensor>
</mujoco>"""
    return xml, courses


def build(n_robots=1, spec=None, visuals=True, seed=0, lane_gap=0.6):
    """Compile the scene. Returns (model, data, courses, [RobotIds])."""
    xml, courses = build_xml(n_robots, spec, visuals, lane_gap, seed)
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    return model, data, courses, [_ids(model, i) for i in range(n_robots)]


# ---------------------------------------------------------------- visual-only four-bar linkage
class LinkAnimator:
    """Moves the (mocap) parallel/knee link meshes so they follow the simulated leg. Visual only."""

    def __init__(self, model, data, ids: RobotIds):
        self.m, self.d, self.ids = model, data, ids
        self.P = np.array([PIN[0] - HIP[0], PIN[1] - HIP[1]])
        K0 = np.array([KNEE[0] - HIP[0], KNEE[1] - HIP[1]])
        I0 = np.array([INNER[0] - HIP[0], INNER[1] - HIP[1]])
        u = I0 - self.P
        self.side = np.sign(u[0] * (K0 - self.P)[1] - u[1] * (K0 - self.P)[0])
        self.psi_par0 = math.atan2(*(K0 - self.P)[::-1])
        self.psi_knl0 = math.atan2(*(I0 - K0)[::-1])
        self.shank = {s: model.body(ids.prefix + f"shank_{s}").id for s in "LR"}

    @staticmethod
    def _ry(t):
        c, s = math.cos(t), math.sin(t)
        return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])

    def update(self):
        if not self.ids.mocap:
            return
        d, ids = self.d, self.ids
        Rb = d.xmat[ids.base].reshape(3, 3)
        pb = d.xpos[ids.base]
        for s, sy in (("L", 1.0), ("R", -1.0)):
            Ib = Rb.T @ (d.xpos[self.shank[s]] - pb)
            I = np.array([Ib[0], Ib[2]])
            u = I - self.P
            D = float(np.clip(np.linalg.norm(u), abs(LINK_PAR - LINK_KNEE) + 1e-4, LINK_PAR + LINK_KNEE - 1e-4))
            u = u / (np.linalg.norm(u) + 1e-12)
            a = (LINK_PAR**2 - LINK_KNEE**2 + D**2) / (2 * D)
            hh = math.sqrt(max(LINK_PAR**2 - a * a, 0.0))
            perp = np.array([-u[1], u[0]])
            K = self.P + a * u + hh * perp
            for cand in (self.P + a * u + hh * perp, self.P + a * u - hh * perp):
                if np.sign(u[0] * (cand - self.P)[1] - u[1] * (cand - self.P)[0]) == self.side:
                    K = cand
            psi_par = math.atan2(K[1] - self.P[1], K[0] - self.P[0])
            psi_knl = math.atan2(I[1] - K[1], I[0] - K[0])
            for name, pt, th in ((f"par_{s}", self.P, self.psi_par0 - psi_par), (f"knl_{s}", K, self.psi_knl0 - psi_knl)):
                mi = ids.mocap[name]
                d.mocap_pos[mi] = pb + Rb @ np.array([pt[0], sy * LEG_Y, pt[1]])
                mujoco.mju_mat2Quat(d.mocap_quat[mi], (Rb @ self._ry(th)).flatten())


if __name__ == "__main__":
    m, d, courses, ids = build(2, visuals=False)
    print("bodies", m.nbody, "geoms", m.ngeom, "joints", m.njnt, "actuators", m.nu, "robots", len(ids))
    mv, dv, _, _ = build(1, visuals=True)
    print("with CAD visuals: geoms", mv.ngeom, "(cross_rod present: %s)" % any(
        mujoco.mj_id2name(mv, mujoco.mjtObj.mjOBJ_MESH, i) == "cross_rod" for i in range(mv.nmesh)))


def reset_robot(model, data, ids: RobotIds, course: Course, h=H_DEF, run_in=0.6, yaw=0.0, x=None):
    """Put one robot (only its own state) back on its lane's start pad, standing, wheels on the ground."""
    x0, y0 = course.spawn_xy(run_in)
    if x is not None:
        x0 = x
    gz = course.height(x0, y0)
    hip, knee = leg_ik(h)
    qp, qv = data.qpos, data.qvel
    qp[ids.qpos_root:ids.qpos_root + 7] = [x0, y0, gz + WHEEL_R + h + 0.001, math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]
    qv[ids.qvel_root:ids.qvel_root + 6] = 0.0
    for s in "LR":
        qp[ids.q_adr[f"hip_{s}"]], qp[ids.q_adr[f"knee_{s}"]], qp[ids.q_adr[f"wheel_{s}"]] = hip, knee, 0.0
        qv[ids.v_adr[f"hip_{s}"]] = qv[ids.v_adr[f"knee_{s}"]] = qv[ids.v_adr[f"wheel_{s}"]] = 0.0
        data.ctrl[ids.act[f"hip_{s}"]], data.ctrl[ids.act[f"knee_{s}"]], data.ctrl[ids.act[f"wheel_{s}"]] = hip, knee, 0.0
