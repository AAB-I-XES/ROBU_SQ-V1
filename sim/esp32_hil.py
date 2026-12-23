#!/usr/bin/env python3
"""
Hardware-in-the-loop: MuJoCo simulates the wheeled biped, a real ESP32-S3 is the brain.

    MuJoCo  --(gyro, accel, wheel speeds, keyboard cmd)-->  ESP32-S3   (USB / UART)
    MuJoCo  <--(wheel torques, hip/knee targets)----------  ESP32-S3

Nothing is wired to the ESP32 except its USB cable. Sensors and motors only exist in the simulation.
The loop is lock-step: every control tick (default 250 Hz) the PC sends one sensor packet and waits for
the ESP32's reply before stepping physics, so the sim stays correct even if the link is slower than real time.

Run     :  python sim/esp32_hil.py                       (auto-detects the ESP32-S3 port, opens the viewer)
           python sim/esp32_hil.py --port COM5           (or /dev/ttyACM0, /dev/cu.usbmodem*)
           mjpython sim/esp32_hil.py                     (macOS needs mjpython for the viewer)
Headless:  python sim/esp32_hil.py --headless            (scripted disturbance/drive test, prints a table)
No board:  python sim/esp32_hil.py --headless --host-brain ../firmware/host_test/host_brain   (same firmware code on the PC)

Keys (click the viewer first):  W/S speed   A/D turn   E/Q body height   X stop   R reset robot
"""
import argparse
import math
import os
import select
import struct
import subprocess
import sys
import time

import numpy as np
import mujoco

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from wheeled_biped_mujoco import BalanceController, H_DEF, H_MIN, H_MAX   # CAD constants + 4-bar visuals

# ---------------------------------------------------------------- protocol (mirror of esp32_brain/protocol.h)
SYNC = b"\xAA\x55"
SENSOR_FMT = "<HBf3f3f2f3f"            # seq, flags, dt, gyro[3], accel[3], wheel_vel[2], cmd v,w,h
ACT_FMT = "<HB2fff3fH"                 # seq, flags, wheel_tau[2], hip, knee, dbg pitch,v,pitch_ref, compute_us
SENSOR_LEN, ACT_LEN = struct.calcsize(SENSOR_FMT), struct.calcsize(ACT_FMT)
assert (SENSOR_LEN, ACT_LEN) == (51, 33)
FLAG_RESET, FLAG_FALLEN = 0x01, 0x01
CONTROL_DECIM = 2                      # 2 ms physics * 2 = 250 Hz control


def crc8(data: bytes) -> int:
    c = 0
    for b in data:
        c ^= b
        for _ in range(8):
            c = ((c << 1) ^ 0x07) & 0xFF if c & 0x80 else (c << 1) & 0xFF
    return c


# ---------------------------------------------------------------- transports
class SerialTransport:
    def __init__(self, port, baud):
        import serial
        from serial.tools import list_ports
        if port == "auto":
            cands = [p for p in list_ports.comports() if p.vid == 0x303A]          # Espressif native USB
            cands = cands or [p for p in list_ports.comports()
                              if any(k in (p.description or "").upper() for k in ("CP210", "CH340", "CH910", "USB SERIAL", "UART"))]
            if not cands:
                names = ", ".join(p.device for p in list_ports.comports()) or "none"
                sys.exit(f"No ESP32 serial port found (ports seen: {names}). Pass --port explicitly.")
            port = cands[0].device
            print(f"[link] using {port} ({cands[0].description})")
        self.ser = serial.Serial()
        self.ser.port, self.ser.baudrate, self.ser.timeout = port, baud, 0.05
        self.ser.dtr = self.ser.rts = False        # don't let the host reset the board while opening the port
        self.ser.open()

    def write(self, b):
        self.ser.write(b)

    def read_some(self, timeout):
        self.ser.timeout = timeout
        b = self.ser.read(1)
        if not b:
            return b""
        return b + self.ser.read(self.ser.in_waiting)

    def flush_input(self):
        self.ser.reset_input_buffer()


class PipeTransport:
    """Spawns a local program (the firmware logic compiled for the PC) instead of a real board."""
    def __init__(self, cmd):
        self.p = subprocess.Popen([cmd], stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0)

    def write(self, b):
        self.p.stdin.write(b)

    def read_some(self, timeout):
        r, _, _ = select.select([self.p.stdout], [], [], timeout)
        return os.read(self.p.stdout.fileno(), 4096) if r else b""

    def flush_input(self):
        pass


class BrainLink:
    def __init__(self, transport, timeout=0.1):
        self.t, self.timeout, self.seq = transport, timeout, 0
        self.rx = bytearray()
        self.rtt_ms, self.timeouts = 0.0, 0
        self.last = None

    def _parse(self):
        while True:
            i = self.rx.find(SYNC)
            if i < 0:
                del self.rx[:-1]
                return None
            if i:
                del self.rx[:i]
            if len(self.rx) < 2 + ACT_LEN + 1:
                return None
            payload = bytes(self.rx[2:2 + ACT_LEN])
            if crc8(payload) == self.rx[2 + ACT_LEN]:
                del self.rx[:3 + ACT_LEN]
                return struct.unpack(ACT_FMT, payload)
            del self.rx[:1]

    def exchange(self, flags, dt, gyro, accel, wvel, cmd):
        self.seq = (self.seq + 1) & 0xFFFF
        payload = struct.pack(SENSOR_FMT, self.seq, flags, dt, *gyro, *accel, *wvel, *cmd)
        t0 = time.perf_counter()
        self.t.write(SYNC + payload + bytes([crc8(payload)]))
        deadline = t0 + self.timeout
        while True:
            pkt = self._parse()
            if pkt is not None:
                if pkt[0] == self.seq:
                    self.rtt_ms += 0.02 * ((time.perf_counter() - t0) * 1e3 - self.rtt_ms)
                    self.last = pkt
                    return pkt
                continue                                   # stale reply, keep reading
            left = deadline - time.perf_counter()
            if left <= 0:
                self.timeouts += 1
                return None
            self.rx += self.t.read_some(left)

    def connect(self, dt, seconds=6.0):
        """Wait until the board answers (it may still be booting after the port was opened)."""
        print("[link] waiting for the ESP32-S3 to answer ...", end="", flush=True)
        t_end = time.time() + seconds
        z3 = (0.0, 0.0, 0.0)
        while time.time() < t_end:
            self.t.flush_input()
            self.rx.clear()
            if self.exchange(FLAG_RESET, dt, z3, (0.0, 0.0, 9.81), (0.0, 0.0), (0.0, 0.0, H_DEF)):
                print(" connected.")
                return True
            print(".", end="", flush=True)
        print(" no reply.")
        return False


# ---------------------------------------------------------------- virtual robot
class Robot:
    """MuJoCo plant: produces sensor readings, applies the brain's commands, holds the operator command."""
    V_MAX, W_MAX, V_STEP, W_STEP, H_STEP = 1.2, 2.5, 0.15, 0.6, 0.02

    def __init__(self, noise=1.0, seed=0):
        self.m = mujoco.MjModel.from_xml_path(os.path.join(HERE, "..", "model", "robot.xml"))
        self.d = mujoco.MjData(self.m)
        self.helper = BalanceController(self.m, self.d)      # only used for reset pose + 4-bar link visuals
        self.dt_ctrl = self.m.opt.timestep * CONTROL_DECIM
        s = self.m.sensor
        self.adr = {n: s(n).adr[0] for n in ("gyro", "accel")}
        self.wdof = [self.m.joint(f"wheel_{c}").dofadr[0] for c in "LR"]
        self.act = {n: self.m.actuator(n).id for n in ("hip_L", "hip_R", "knee_L", "knee_R", "wheel_L", "wheel_R")}
        self.bid = self.m.body("base").id
        self.rng = np.random.default_rng(seed)
        self.noise = noise
        self.gyro_bias = self.rng.normal(0, 0.002, 3) * noise     # rad/s, constant per run
        self.v_cmd = self.w_cmd = 0.0
        self.h_cmd = H_DEF
        self.reset_flag = True
        self.reset()

    # ---- operator
    def key(self, keycode):
        try:
            c = chr(keycode).upper()
        except ValueError:
            c = ""
        if c == "W" or keycode == 265:
            self.v_cmd = min(self.v_cmd + self.V_STEP, self.V_MAX)
        elif c == "S" or keycode == 264:
            self.v_cmd = max(self.v_cmd - self.V_STEP, -self.V_MAX)
        elif c == "A" or keycode == 263:
            self.w_cmd = min(self.w_cmd + self.W_STEP, self.W_MAX)
        elif c == "D" or keycode == 262:
            self.w_cmd = max(self.w_cmd - self.W_STEP, -self.W_MAX)
        elif c == "E":
            self.h_cmd = min(self.h_cmd + self.H_STEP, H_MAX)
        elif c == "Q":
            self.h_cmd = max(self.h_cmd - self.H_STEP, H_MIN)
        elif c == "X":
            self.v_cmd = self.w_cmd = 0.0
        elif c == "R":
            self.reset_request = True

    reset_request = False

    def reset(self):
        self.helper.reset_robot()                      # standing pose, legs at default height
        self.d.qpos[2] -= 0.009                        # wheels touch the floor (no drop at start)
        mujoco.mj_forward(self.m, self.d)
        self.helper.update_visuals()
        self.v_cmd = self.w_cmd = 0.0
        self.h_cmd = H_DEF
        self.reset_flag = True                         # tell the brain on the next packet
        self.reset_request = False

    # ---- sensors (what a real IMU + encoders would report)
    def sensors(self):
        sd = self.d.sensordata
        gyro = sd[self.adr["gyro"]:self.adr["gyro"] + 3] + self.gyro_bias + self.rng.normal(0, 0.004 * self.noise, 3)
        accel = sd[self.adr["accel"]:self.adr["accel"] + 3] + self.rng.normal(0, 0.05 * self.noise, 3)
        wvel = [float(self.d.qvel[a]) + self.rng.normal(0, 0.02 * self.noise) for a in self.wdof]
        return gyro, accel, wvel

    def apply(self, pkt):
        _, _, tau, hip, knee = pkt[0], pkt[1], pkt[2:4], pkt[4], pkt[5]
        a = self.act
        self.d.ctrl[a["wheel_L"]], self.d.ctrl[a["wheel_R"]] = tau
        self.d.ctrl[a["hip_L"]] = self.d.ctrl[a["hip_R"]] = hip
        self.d.ctrl[a["knee_L"]] = self.d.ctrl[a["knee_R"]] = knee

    def step_physics(self):
        for _ in range(CONTROL_DECIM):
            mujoco.mj_step(self.m, self.d)

    # ---- ground truth (for display / test only; the brain never sees this)
    def truth(self):
        R = self.d.xmat[self.bid].reshape(3, 3)
        pitch = math.atan2(-R[2, 0], math.hypot(R[0, 0], R[1, 0]))
        fwd = R[:2, 0] / (np.linalg.norm(R[:2, 0]) + 1e-9)
        v = float(self.d.qvel[0] * fwd[0] + self.d.qvel[1] * fwd[1])
        return pitch, v, float(self.d.qvel[5]), float(self.d.xpos[self.bid][2])


def tick(robot, link):
    """One control period: sensors -> ESP32 -> actuators -> physics.  Returns reply packet (or None on timeout)."""
    gyro, accel, wvel = robot.sensors()
    flags = FLAG_RESET if robot.reset_flag else 0
    pkt = link.exchange(flags, robot.dt_ctrl, gyro, accel, wvel, (robot.v_cmd, robot.w_cmd, robot.h_cmd))
    if pkt is not None:
        robot.reset_flag = False                       # only once the brain has acknowledged it
        robot.apply(pkt)
    elif link.last is not None and not flags:
        robot.apply(link.last)                         # link hiccup: hold previous command
    robot.step_physics()
    return pkt


# ---------------------------------------------------------------- runners
def run_viewer(robot, link, realtime=True):
    import mujoco.viewer
    print("Keys (click the viewer first):  W/S speed   A/D turn   E/Q height   X stop   R reset")
    m, d = robot.m, robot.d
    with mujoco.viewer.launch_passive(m, d, key_callback=robot.key) as v:
        v.cam.distance, v.cam.elevation, v.cam.azimuth = 2.0, -12, 145
        v.cam.lookat[:] = [0, 0, 0.3]
        n, t_wall0, last_print = 0, time.perf_counter(), 0.0
        while v.is_running():
            if robot.reset_request:
                robot.reset()
                n, t_wall0 = 0, time.perf_counter()
            pkt = tick(robot, link)
            n += 1
            if n % 4 == 0:                                       # ~60 fps
                robot.helper.update_visuals()
                v.cam.lookat[:2] = d.qpos[:2]
                v.sync()
            now = time.perf_counter()
            if now - last_print > 0.5 and pkt is not None:
                last_print = now
                tp, tv, _, _ = robot.truth()
                print(f"\rcmd v={robot.v_cmd:+.2f} w={robot.w_cmd:+.2f} h={robot.h_cmd:.2f} | "
                      f"pitch true {math.degrees(tp):+6.2f} est {math.degrees(pkt[6]):+6.2f} deg | "
                      f"v true {tv:+5.2f} est {pkt[7]:+5.2f} | ESP32 {pkt[9]:3d} us  RTT {link.rtt_ms:4.1f} ms  "
                      f"timeouts {link.timeouts}{'  FALLEN' if pkt[1] & FLAG_FALLEN else ''}   ", end="", flush=True)
            if realtime:
                ahead = n * robot.dt_ctrl - (time.perf_counter() - t_wall0)
                if ahead > 0:
                    time.sleep(ahead)


def run_headless(robot, link, seconds=24.0):
    """Same scripted test as the original demo: shove, forward, back, spin, crouch, stand tall."""
    script = [(0, 0, 0, H_DEF), (6, 0.6, 0, H_DEF), (10, -0.4, 0, H_DEF), (14, 0, 1.2, H_DEF),
              (18, 0, 0, 0.33), (21, 0, 0, 0.41)]
    robot.reset()
    dt, si = robot.dt_ctrl, 0
    print("  t[s]  v_cmd  v_true  v_esp  w_cmd  w_true  h_cmd  base_z  pitch_true  pitch_esp  esp_us")
    fell, max_err = False, 0.0
    t_start = time.perf_counter()
    for n in range(int(seconds / dt)):
        t = n * dt
        while si < len(script) and t >= script[si][0]:
            _, robot.v_cmd, robot.w_cmd, robot.h_cmd = script[si]
            si += 1
        if abs(t - 3.0) < dt / 2:                                # shove
            robot.d.qvel[0] += 0.4
            robot.d.qvel[4] += 0.8
        pkt = tick(robot, link)
        if pkt is None:
            print("ERROR: no reply from the brain at t=%.2f s" % t)
            return False
        tp, tv, tw, z = robot.truth()
        max_err = max(max_err, abs(math.degrees(tp - pkt[6])))
        if pkt[1] & FLAG_FALLEN or abs(tp) > 0.9:
            print(f"FELL at t={t:.2f}s")
            return False
        if n % 125 == 0:
            print("%6.1f %6.2f %7.2f %6.2f %6.2f %7.2f %6.2f %7.3f %10.2f %10.2f %6d" %
                  (t, robot.v_cmd, tv, pkt[7], robot.w_cmd, tw, robot.h_cmd, z,
                   math.degrees(tp), math.degrees(pkt[6]), pkt[9]))
    print(f"RESULT: stayed upright for {seconds:.0f} s | max |pitch estimate error| {max_err:.2f} deg | "
          f"timeouts {link.timeouts} | wall time {time.perf_counter() - t_start:.1f} s")
    return True


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="auto", help="serial port of the ESP32-S3 (default: auto-detect)")
    ap.add_argument("--baud", type=int, default=921600, help="only matters when using a UART bridge chip")
    ap.add_argument("--host-brain", metavar="EXE", help="use the firmware logic compiled for the PC instead of a board")
    ap.add_argument("--headless", action="store_true", help="no window; run the scripted test")
    ap.add_argument("--no-noise", action="store_true", help="perfect sensors (default adds IMU / encoder noise)")
    ap.add_argument("--no-realtime", action="store_true", help="viewer: run as fast as the link allows")
    args = ap.parse_args()

    robot = Robot(noise=0.0 if args.no_noise else 1.0)
    transport = PipeTransport(args.host_brain) if args.host_brain else SerialTransport(args.port, args.baud)
    link = BrainLink(transport)
    if not link.connect(robot.dt_ctrl):
        sys.exit("The ESP32-S3 did not answer. Check: firmware flashed, correct port, no serial monitor open, "
                 "USB CDC On Boot matches the port you plugged in.")
    ok = True
    if args.headless:
        ok = run_headless(robot, link)
    else:
        run_viewer(robot, link, realtime=not args.no_realtime)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
