"""Hardware-free tests for the v6 model, terrain, environment and trainer."""
import math
import os
import subprocess
import sys

import numpy as np
import pytest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(ROOT, "sim")); sys.path.insert(0, os.path.join(ROOT, "train"))
import mujoco  # noqa: E402
import scene  # noqa: E402
from terrain import Course, CourseSpec  # noqa: E402
from wheelleg_env import WheelLegEnv, OBS_DIM, ACT_DIM  # noqa: E402


def test_cross_rod_removed_everywhere():
    assert "cross_rod" not in open(os.path.join(ROOT, "model", "robot.xml")).read()
    xml, _ = scene.build_xml(2, visuals=True)
    assert "cross_rod" not in xml


def test_legs_are_independent():
    m, d, courses, ids = scene.build(1, visuals=False)
    r = ids[0]
    scene.reset_robot(m, d, r, courses[0]); mujoco.mj_forward(m, d)
    hip_R0 = d.qpos[r.q_adr["hip_R"]]
    hip, knee = scene.leg_ik(0.30)
    d.ctrl[r.act["hip_L"]], d.ctrl[r.act["knee_L"]] = hip, knee          # command ONLY the left leg
    for _ in range(100):
        mujoco.mj_step(m, d)
    assert abs(d.qpos[r.q_adr["hip_L"]] - hip) < 0.05
    assert abs(d.qpos[r.q_adr["hip_R"]] - hip_R0) < 0.02                  # right leg stays where it was
    assert len({r.act[k] for k in r.act}) == 6                           # six separate motors


def test_terrain_heights_and_in_place_update():
    c = Course(CourseSpec(step_rise=0.1, n_steps=3), origin=(0, 0))
    assert c.height(c.x0 + c.u_up + 0.1) == pytest.approx(0.1)
    assert c.height(c.x0 + c.u_top + 0.2) == pytest.approx(0.3)           # platform
    assert c.height(c.x0 + c.u_end + 0.1) == pytest.approx(0.0)
    m, d, courses, ids = scene.build(1, visuals=False)
    cc = courses[0]
    cc.set_params(step_rise=0.12, mu_slip=0.2); cc.apply(m)
    g = m.geom("t0_up2")
    assert g.size[2] == pytest.approx((2 * 0.12 + scene.Course.__init__.__globals__["DEPTH"]) / 2)
    assert m.geom("t0_slip").friction[0] == pytest.approx(0.2)


def test_env_api_and_baseline_balances():
    e = WheelLegEnv(4, seed=0, difficulty=0.0, domain_rand=False)
    o, _ = e.reset()
    assert o.shape == (4, OBS_DIM)
    done = 0
    for _ in range(300):
        o, r, te, tr, info = e.step(np.zeros((4, ACT_DIM)))
        assert np.isfinite(o).all() and np.isfinite(r).all()
        done += len(info["episodes"])
    assert done == 0                                                      # PID baseline alone stays up 6 s


def test_hop_leaves_the_ground():
    e = WheelLegEnv(2, seed=0, difficulty=0.0, domain_rand=False)
    e.reset()
    clear = 0.0
    for k in range(60):
        a = np.zeros((2, ACT_DIM))
        if k == 20:
            a[:, 6] = 1.0
        e.step(a)
        clear = max(clear, e.d.xpos[e.wheel_bodies[0, 0], 2] - scene.WHEEL_R)
    assert clear > 0.10


def test_ppo_gradients_and_update():
    from ppo import MLP, PPO
    rng = np.random.default_rng(0)
    net = MLP([5, 7, 3], rng, out_gain=1.0)
    x, w = rng.normal(size=(4, 5)), rng.normal(size=(4, 3))
    net.forward(x, cache=True); grads = net.backward(w)
    f = lambda: (net.forward(x) * w).sum()
    for p, g in zip(net.params(), grads):
        flat = p.reshape(-1)
        for k in range(min(4, flat.size)):
            o = flat[k]; flat[k] = o + 1e-6; a = f(); flat[k] = o - 1e-6; b = f(); flat[k] = o
            assert abs((a - b) / 2e-6 - g.reshape(-1)[k]) < 1e-5
    ppo = PPO(6, 2, (16, 16), minibatch=32)
    o = rng.normal(size=(128, 6)); a, lp = ppo.act(o)
    before = ppo.pi.W[0].copy()
    st = ppo.update(o, a, lp, rng.normal(size=128), rng.normal(size=128))
    assert np.isfinite(st["vloss"])
    small = PPO(6, 2, (16, 16), minibatch=512)             # fewer samples than a minibatch
    before = small.pi.W[0].copy()
    small.update(o, a, lp, rng.normal(size=128), rng.normal(size=128))
    assert not np.array_equal(before, small.pi.W[0])


def test_training_script_smoke(tmp_path):
    out = tmp_path / "run"
    subprocess.run([sys.executable, os.path.join(ROOT, "train", "train.py"), "--robots", "4", "--steps", "1500",
                    "--horizon", "32", "--out", str(out)], check=True, capture_output=True, timeout=240)
    assert (out / "latest.npz").exists()
    from ppo import Policy
    act = Policy(str(out / "latest.npz"))(np.zeros((1, OBS_DIM)))
    assert act.shape == (1, ACT_DIM)


def test_gymnasium_wrapper():
    gym = pytest.importorskip("gymnasium")
    from wheelleg_env import WheelLegGymEnv
    from gymnasium.utils.env_checker import check_env
    check_env(WheelLegGymEnv(seed=1))
