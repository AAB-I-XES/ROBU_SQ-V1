# Wheel-legged biped in MuJoCo: ESP32-S3 hardware-in-the-loop + RL for stairs, ice and rough ground

[![CI](../../actions/workflows/ci.yml/badge.svg)](../../actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/license-MIT-green.svg)](LICENSE)

Two things in one repo, both on the same CAD-based **wheel-legged biped** simulated in [MuJoCo](https://mujoco.org):

1. **Hardware-in-the-loop:** the balance controller runs on a **physical ESP32-S3** (details below).
2. **Reinforcement learning:** many robots with **fully independent legs** (no joined axle) train in parallel on terrain with
   **stairs, slippery ice and rough ground**, and can **hop** up steps. See [Training](#training-many-robots-on-stairs-ice-and-rough-ground).

The HIL part:
A self-balancing **wheeled-biped robot simulated in MuJoCo** with its balance controller running on a **physical ESP32-S3**. This is
**hardware-in-the-loop (HIL)** simulation: you don't need to build the robot. The motors, IMU and encoders
exist only in the simulator, and the ESP32 is connected by nothing but its USB cable.

<p align="center"><img src="docs/robot.png" width="560" alt="Wheeled biped in MuJoCo"></p>

```
        PC                                              ESP32-S3 (real hardware)
 ┌───────────────────┐   gyro, accel, wheel speeds,   ┌─────────────────────────┐
 │  MuJoCo physics   │ ─────── operator command ────▶ │ complementary filter    │
 │  + virtual IMU    │        (USB-CDC / UART)        │ speed estimate          │
 │  + virtual motors │ ◀──── wheel torques, hip/knee ─│ speed→pitch→torque PID  │
 │  + keyboard       │            targets             │ yaw PI, leg-height IK   │
 └───────────────────┘                                └─────────────────────────┘
```

## Why this is useful
- Develop and tune real embedded control code **before** the mechanics exist.
- Exercise the real MCU's timing, float math and serial stack. The controller reports its compute time per tick.
- The brain only sees sensor-like signals (noisy gyro/accel/encoders), never the simulator's ground truth.
- No hardware at all? The same firmware code also builds for your PC and runs in CI.


## Training many robots on stairs, ice and rough ground

<p align="center"><img src="docs/fleet.png" width="720" alt="Several robots, each in its own lane: ice, rough, stairs up, platform, stairs down"></p>

```bash
pip install -r requirements.txt
python train/train.py --robots 32 --procs 4 --steps 20e6 --out runs/stairs   # PPO, curriculum 0 -> 1 (flat ... 12 cm stairs + ice)
python train/view_fleet.py --policy runs/stairs/best.npz                      # watch 6 robots, lanes get harder left to right
python train/view_fleet.py --scripted                                         # PID balance + rule-based hop, no training
python train/view_fleet.py --policy checkpoints/demo_0.7M_steps.npz           # tiny early demo checkpoint
```
* **Independent legs:** 6 motors per robot (hip, knee, wheel per side), controlled separately; the cross-rod between the
  wheels is gone. Motors have realistic torque limits (24 N.m legs, 4 N.m wheels), friction, damping and rotor inertia.
* **Terrain:** ice patch (mu down to 0.08), rough bumps, stairs up/down up to 12 cm, platform; randomised in place every episode.
* **Many robots:** N robots share one MuJoCo model (one lane each); `--procs` runs several such models on all your cores.
  About 3-5k robot-steps/s per core without graphics.
* **Hopping:** the wheel radius is 6 cm, so tall stairs cannot be rolled over. The policy has a hop trigger
  (crouch, push, flight, landing) and learns when to use it. The robot can physically clear 25+ cm of flight and a scripted
  hop gets it onto an 8 cm step.
* **Starts balanced:** residual RL on top of the classical controller; `--scratch` for pure RL.

> **Status:** the environment, trainer, curriculum and viewer are tested (`make test`). Learning to hop *multi-step stairs*
> takes far longer than one laptop session; the bundled checkpoint is an early 0.7M-step demo that has not learned stairs yet.
> Details and tuning tips: [docs/training.md](docs/training.md).

## Hardware-in-the-loop quick start

### 1. Flash the ESP32-S3
Requires [PlatformIO](https://platformio.org) or Arduino IDE with the ESP32 core.

```bash
cd firmware/esp32_brain
pio run -e usb -t upload      # board's native "USB" port  (USB CDC)
# or
pio run -e uart -t upload     # board's "UART"/COM port (CP210x / CH340)
```
Arduino IDE: open `firmware/esp32_brain/esp32_brain.ino`, board **ESP32S3 Dev Module**, and set
*Tools → USB CDC On Boot* to **Enabled** for the USB port (Disabled for the UART port).

### TFT face (optional)
An ST7789 240x240 SPI display shows the robot's mood: asleep (no data), neutral, happy, looking left/right,
worried (off balance), crouching, fallen and relieved. Set your pins and panel size at the top of
`firmware/esp32_brain/display.h`. Default wiring: CS 10, DC 9, RST 8, MOSI 11, SCLK 12, plus 3V3 and GND.
Arduino IDE users also need the *Adafruit GFX* and *Adafruit ST7735 and ST7789* libraries.

<p><img src="docs/faces.png" width="720" alt="Face expressions"></p>

### 2. Run the simulation
```bash
pip install -r requirements.txt
python sim/esp32_hil.py                  # auto-detects the board, opens the 3-D viewer
python sim/esp32_hil.py --port COM5      # or /dev/ttyACM0, /dev/cu.usbmodemXXXX
mjpython sim/esp32_hil.py                # macOS requires mjpython for the viewer
```
Click the viewer window, then:

| Key | Action | Key | Action |
|---|---|---|---|
| W / ↑ | faster forward | E | raise body |
| S / ↓ | faster backward | Q | lower body |
| A / ← | turn left | X | stop |
| D / → | turn right | R | reset robot |

The terminal shows, live: command, the ESP32's pitch/speed estimates vs the true values, ESP32 compute time
per tick, link round-trip time and timeouts.

> Close any serial monitor first. It would take the port away from the simulator.

### 3. No board? Run the firmware logic on your PC
```bash
make sim-test      # compiles firmware/esp32_brain/brain.h for the PC and runs the scripted test
make test          # pytest suite (the same thing CI runs)
```

## Scripted self-test
`python sim/esp32_hil.py --headless` drives a fixed sequence: a shove at 3 s, forward, backward, a spin,
crouch, then stand tall. It exits 0 if the robot stays upright for 24 s and prints a table comparing true
and ESP32-estimated pitch/speed.

## Repository layout
```
model/                 MuJoCo model (robot.xml, no cross-rod) + CAD meshes (STL)
sim/
  esp32_hil.py         HIL bridge: MuJoCo <-> ESP32 (serial or local pipe)
  wheeled_biped_mujoco.py   original standalone demo (pure-Python PID, no hardware)
  scene.py terrain.py  v6 multi-robot scene builder, realistic motors, procedural stairs / ice / rough lanes
  wheelleg_env.py      batched RL environment (+ Gymnasium wrapper), baseline.py PID balancer, skills.py hop
train/                 ppo.py (NumPy PPO), train.py (parallel + curriculum), view_fleet.py
checkpoints/           early demo policy

firmware/
  esp32_brain/         ESP32-S3 Arduino/PlatformIO firmware
    brain.h            the controller (plain C++, no Arduino calls)
    protocol.h         wire protocol
    esp32_brain.ino    serial framing, timing
  host_test/           brain.h compiled for the PC (CI + no-board testing)
tests/                 pytest: protocol + closed-loop balance test
docs/                  protocol and design notes
```

## How it works

**Control (250 Hz, runs on the ESP32):**
1. *Attitude*: complementary filter fuses gyro (fast) and accelerometer (drift-free, ignored while the
   accel magnitude is far from 1 g) into pitch.
2. *Speed*: wheel encoder speed plus a gyro term for the body swinging about the axle, low-passed. The
   wheels are very light, so unfiltered wheel speed feeds back into torque fast enough to make the loop ring.
3. *Cascade*: speed PI → pitch reference → pitch PID (with gyro as the D term) → common wheel torque;
   yaw-rate PI → differential torque.
4. *Legs*: slew-limited height command → 2-link inverse kinematics → hip/knee position targets. The
   parallel-link and knee-link parts are visual only and are animated from the simulated pose.
5. *Safety*: |pitch| > 0.9 rad cuts the wheels.

**Link:** lock-step. Each control tick the PC sends one sensor frame and waits for the ESP32's reply before
stepping physics, so the simulation stays correct even when the link is slower than real time. Real-time
viewing needs a round trip under 4 ms; native USB is typically fine. See [docs/protocol.md](docs/protocol.md).

**Sim realism knobs:** IMU and encoder noise plus a constant gyro bias are on by default (`--no-noise` to
disable). The robot starts standing with the wheels on the floor.

## Tuning and extending
- Gains and geometry constants are at the top of `firmware/esp32_brain/brain.h`. Tune, re-flash, re-run.
- To add a sensor or actuator, extend the structs in `protocol.h` and the matching `struct` formats at the
  top of `sim/esp32_hil.py`, and update the size assertions. `tests/` catches mismatches.
- Ideas: LQR or MPC on the ESP32, WiFi/UDP transport, simulated link latency or packet loss, terrain,
  jump controller using the leg DOF, ROS 2 bridge.

## Troubleshooting
| Symptom | Likely cause |
|---|---|
| "The ESP32-S3 did not answer" | not flashed; wrong port; serial monitor open; *USB CDC On Boot* doesn't match the port you plugged into |
| Auto-detect finds nothing | pass `--port` explicitly; check the cable carries data |
| Viewer runs slower than real time | link round trip > 4 ms (see RTT in the terminal); try native USB, or `--no-realtime` |
| Timeouts counter climbing | flaky cable/hub or too low a baud on a UART bridge (default 921600) |
| macOS viewer error | run with `mjpython` |

## Contributing
Issues and pull requests are welcome. See [CONTRIBUTING.md](CONTRIBUTING.md).

## License
Code is released under the [MIT License](LICENSE). The CAD meshes in `model/meshes/` are included under the
same license unless stated otherwise.

## Longer training
`checkpoints/trained_best.npz` (about 4M steps) succeeds on 95% of flat runs but only 15% with stairs up to 12 cm
(100 episodes each, `python train/evaluate.py --policy checkpoints/trained_best.npz`). To keep training on your PC:

    python train/train.py --robots 32 --steps 20e6 --out runs/long --resume checkpoints/trained_best.npz --difficulty 0.4

If interrupted, resume from `runs/long/latest.npz`. The policy runs in simulation only, not on the ESP32.

## LQR + 4 PID controller and stable jump (simulation only)
`sim/lqr_control.py`: LQR wheel balance (gains computed from the model at each leg height), PID loops for ride
height, roll, heading and yaw rate, and a crouch / push / flight / landing jump.

    python sim/test_jump.py          # 40 jumps at 0, 0.4 and 0.8 m/s
    python sim/test_jump.py --view   # watch it (macOS: mjpython)
    python sim/test_step.py          # drive vs jump onto a single step
    python sim/test_stairs.py --view # hops up a 4-step, 4.8 cm staircase on its own

It reads speed, attitude and wheel contact from the simulator and is not yet ported to the ESP32 firmware.

## Open world

    python sim/world.py          # arrows drive/turn, Enter jump, Home autopilot, End restart (macOS: mjpython)
    python sim/world.py --test   # six robots on autopilot, no window (--robots 1 for one)

<img src="docs/world.png" width="720" alt="World">

    python sim/test_balance.py --view   # one-sided bump: each leg adjusts on its own
