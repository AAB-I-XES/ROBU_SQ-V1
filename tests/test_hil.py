"""Tests that need no hardware: protocol sanity + closed-loop run of the firmware logic compiled for the PC."""
import math
import os
import subprocess
import sys

import pytest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(ROOT, "sim"))
import esp32_hil as hil  # noqa: E402

HOST = os.path.join(ROOT, "firmware", "host_test", "host_brain")


@pytest.fixture(scope="session")
def host_brain():
    subprocess.run(["g++", "-O2", "-std=c++17", "-Wall", "-Wextra", "-o", HOST,
                    HOST + ".cpp"], check=True)
    return HOST


def test_crc8_known_vector():
    assert hil.crc8(b"123456789") == 0xF4          # CRC-8 (poly 0x07) check value


def test_struct_sizes_match_c_header():
    assert hil.SENSOR_LEN == 51 and hil.ACT_LEN == 33
    hdr = open(os.path.join(ROOT, "firmware", "esp32_brain", "protocol.h")).read()
    assert "sizeof(SensorPkt) == 51" in hdr and "sizeof(ActuatorPkt) == 33" in hdr


def test_brain_replies_and_echoes_seq(host_brain):
    link = hil.BrainLink(hil.PipeTransport(host_brain))
    pkt = link.exchange(hil.FLAG_RESET, 0.004, (0, 0, 0), (0, 0, 9.81), (0, 0), (0, 0, 0.385))
    assert pkt is not None and pkt[0] == link.seq
    assert abs(pkt[6]) < 1e-3                      # level IMU -> ~0 pitch estimate


def test_brain_balances_through_scripted_run(host_brain):
    robot = hil.Robot(noise=1.0)
    link = hil.BrainLink(hil.PipeTransport(host_brain))
    assert link.connect(robot.dt_ctrl)
    assert hil.run_headless(robot, link, seconds=24.0)
    assert link.timeouts == 0
