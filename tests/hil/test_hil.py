"""Hardware-in-the-loop tests: the real board on a USB-CAN adapter.

Skipped unless FOC_HIL_INTERFACE / FOC_HIL_CHANNEL are set, e.g.

    FOC_HIL_INTERFACE=pcan FOC_HIL_CHANNEL=PCAN_USBBUS1 pytest tests/hil -v

The rig: drive + test motor (free shaft or flywheel) + 24 V supply, node 1.
Fault-injection tests that need extra hardware (relay on the encoder
supply, programmable supply for over-voltage) are marked and skipped when
FOC_HIL_FAULT_RIG is not set.
"""
from __future__ import annotations

import os
import struct
import time
from pathlib import Path

import pytest

IFACE = os.environ.get("FOC_HIL_INTERFACE")
CHANNEL = os.environ.get("FOC_HIL_CHANNEL")
NODE = int(os.environ.get("FOC_HIL_NODE", "1"))
EDS = Path(__file__).resolve().parents[2] / "tools" / "eds" / "foc_servo_drive.eds"

pytestmark = pytest.mark.skipif(not (IFACE and CHANNEL), reason="no HIL rig configured")
fault_rig = pytest.mark.skipif(not os.environ.get("FOC_HIL_FAULT_RIG"), reason="no fault-injection rig")

CPR = 16384


@pytest.fixture(scope="module")
def node():
    canopen = pytest.importorskip("canopen")
    net = canopen.Network()
    net.connect(interface=IFACE, channel=CHANNEL, bitrate=1_000_000)
    n = net.add_node(NODE, str(EDS))
    n.sdo.RESPONSE_TIMEOUT = 1.0
    n.nmt.state = "PRE-OPERATIONAL"
    yield n
    try:
        n.sdo["Controlword"].raw = 0x06
    finally:
        net.disconnect()


def sw(n) -> int:
    return n.sdo["Statusword"].raw


def enable(n, mode: int) -> None:
    n.sdo["Controlword"].raw = 0x80        # fault reset
    n.sdo["Controlword"].raw = 0x00
    n.sdo["Modes of operation"].raw = mode
    for cw in (0x06, 0x07, 0x0F):
        n.sdo["Controlword"].raw = cw
        time.sleep(0.02)
    assert sw(n) & 0x6F == 0x27, f"statusword {sw(n):#06x} error {n.sdo['Error code'].raw:#06x}"


def test_identity_and_version(node):
    assert node.sdo["Device type"].raw == 0x00020192
    assert node.sdo["Supported drive modes"].raw & (1 << 7)     # CSP
    version = node.sdo["Manufacturer software version"].raw
    assert version.count(".") == 2


def test_bus_voltage_and_temperature_plausible(node):
    vbus = struct.unpack("<f", node.sdo.upload(0x2030, 1))[0]
    temp = struct.unpack("<f", node.sdo.upload(0x2030, 2))[0]
    assert 10.0 < vbus < 56.0
    assert -10.0 < temp < 80.0


def test_drive_is_calibrated(node):
    assert node.sdo.upload(0x2020, 2)[0] == 1, "run tools/commission.py calibrate first"


def test_velocity_step(node):
    enable(node, 9)                                            # CSV
    target = 2 * CPR                                           # 2 rev/s
    node.sdo["Target velocity"].raw = target
    time.sleep(0.5)
    v = [node.sdo["Velocity actual value"].raw for _ in range(20)]
    node.sdo["Target velocity"].raw = 0
    time.sleep(0.2)
    node.sdo["Controlword"].raw = 0x06
    mean = sum(v) / len(v)
    assert abs(mean - target) < 0.03 * target


def test_profile_position_move(node):
    node.sdo["Profile velocity"].raw = CPR
    node.sdo["Profile acceleration"].raw = 10 * CPR
    node.sdo["Profile deceleration"].raw = 10 * CPR
    enable(node, 1)                                            # PP
    start = node.sdo["Position actual value"].raw
    node.sdo["Target position"].raw = start + CPR
    node.sdo["Controlword"].raw = 0x1F
    node.sdo["Controlword"].raw = 0x0F
    t0 = time.time()
    while not sw(node) & (1 << 10):
        assert time.time() - t0 < 5.0, "target not reached"
        time.sleep(0.02)
    err = node.sdo["Position actual value"].raw - (start + CPR)
    node.sdo["Controlword"].raw = 0x06
    assert abs(err) <= 20


def test_quick_stop(node):
    enable(node, 9)
    node.sdo["Target velocity"].raw = 4 * CPR
    time.sleep(0.4)
    node.sdo["Controlword"].raw = 0x0B                         # quick stop
    t0 = time.time()
    while sw(node) & 0x4F != 0x40:
        assert time.time() - t0 < 2.0
        time.sleep(0.01)
    assert abs(node.sdo["Velocity actual value"].raw) < CPR // 10


def test_heartbeat_loss_faults_enabled_drive(node):
    node.sdo["Consumer heartbeat time"][1].raw = (0x7F << 16) | 100   # watch node 127, 100 ms
    try:
        enable(node, 10)                                       # CST, zero torque
        # nobody sends heartbeats as node 127 -> a timeout only fires once one was seen
        node.network.send_message(0x77F, b"\x05")
        time.sleep(0.3)
        assert sw(node) & 0x08, "expected a comms-timeout fault"
        assert node.sdo["Error code"].raw == 0x8130
    finally:
        node.sdo["Consumer heartbeat time"][1].raw = 0
        node.sdo["Controlword"].raw = 0x80


@fault_rig
def test_encoder_disconnect_trips(node):
    import hil_rig  # site-specific relay control, not in this repo
    enable(node, 9)
    hil_rig.encoder_power(False)
    time.sleep(0.05)
    hil_rig.encoder_power(True)
    assert node.sdo["Error code"].raw == 0x7305
