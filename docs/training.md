# Training notes (v6 model, terrain, PPO)

## The robot (`sim/scene.py`)
| Item | Value |
|---|---|
| Legs | 2 fully independent legs: hip, knee, wheel each with its own motor. The visual cross-rod that tied the wheels together is removed (also from `model/robot.xml`). |
| Leg motors | position-controlled, kp 180 / kv 6, **24 N·m peak**, 0.4 viscous (back-EMF-like), 0.1 N·m friction, 0.012 rotor inertia (QDD / GO-M8010 class) |
| Wheel motors | torque-controlled, **4 N·m peak**, 0.01 damping, 0.005 friction |
| Leg range | height 0.20-0.47 m (crouch to nearly straight); hip -80..90 deg, knee -160..0 deg |
| Wheel | R = 0.06 m (CAD). A stair taller than ~3-4 cm cannot be rolled over, so it must be hopped |
| Contacts | tires + leg capsules + chassis collide with terrain; robots never collide with each other; terrain friction overrides the tire (priority 1), so ice is really slippery |
| Physics | 2 ms step, implicitfast; policy at 50 Hz (10 substeps) |

Measured on this model: a scripted hop gives 25-34 cm of wheel clearance, and PID balance + hop clears a single 8 cm step when
triggered 15-25 cm before the edge. Open-loop hops on 10-12 cm steps or on 4-step stairs fail at landing/recovery. That
gap is what the learner is for.

## Terrain (`sim/terrain.py`)
flat start, ice patch, rough ground, stairs up, platform, stairs down. Built from box geoms; the trainer changes step height,
ice friction and bump height *in place* every episode (no recompilation). `difficulty` 0..1 maps to stairs up to 12 cm,
ice mu down to 0.08 and bumps up to 3 cm.

## Environment (`sim/wheelleg_env.py`)
* N robots in **one** MuJoCo model, each in its own lane; finished robots reset individually.
* Action (7): `hip_L knee_L hip_R knee_R wheel_L wheel_R hop`. Legs are commanded independently.
* Observation (38): hop phase, gravity vector, gyro, body-frame velocity, leg angles, joint velocities, last action, command
  (speed, yaw rate, height), 8-point height scan 0.15-1.5 m ahead.
* **Residual mode (default):** the classical balancer (`sim/baseline.py`, heading/lane keeping included) produces a stable
  baseline and the policy adds corrections, so learning starts from "already balances". `--scratch` learns everything from zero.
  Baseline alone: ~85% of flat lanes completed.
* **Hop skill:** `hop > 0.5` runs crouch -> push -> flight -> landing (`sim/skills.py`). The policy learns *when* to hop and
  how to stabilise the landing with leg and wheel corrections. Leg commands are low-passed (alpha 0.12) because raw
  white-noise leg targets knock the balancer over during exploration.
* Reward: speed tracking, yaw tracking, uprightness, body height, forward progress, small torque / action-rate penalties,
  hop-spam penalty, success bonus (+10), fall penalty (-5).
* Domain randomisation: body mass +-10-15%, leg kp +-20%, torque limit -20%, 1-step action latency on half the robots,
  sensor noise, start height / yaw.

## Trainer (`train/ppo.py`, `train/train.py`)
Pure-NumPy PPO (gradients unit-tested against finite differences) so it runs anywhere MuJoCo does. `--procs` spreads robots
over processes. Measured here (1 CPU core): ~3-5k robot-steps/s, i.e. ~1M steps in 4-5 minutes. The curriculum raises
difficulty by 0.1 whenever >70% of recent episodes succeed.

Single-robot Gymnasium wrapper: `from wheelleg_env import WheelLegGymEnv` (passes `check_env`), if you prefer
Stable-Baselines3 or similar.

## Honest status
* Verified: model, terrain, environment, trainer, curriculum, fleet viewer, tests.
* A 0.7M-step demo checkpoint (`checkpoints/`) only slightly improves on the plain balancer for ice and rough ground. It has
  **not** learned stairs. Stair hopping needs far more training than a laptop session; expect tens of millions of steps and
  some reward tuning. Start with `make train PROCS=<cores>` and watch `runs/*/log.csv`.
* Things to try if progress stalls: more robots / cores, `--episode-s`, hop parameters in `sim/skills.py`, reward weights at the
  top of `WheelLegEnv.step`, and a larger `LEG_ALPHA` once the policy is stable.
