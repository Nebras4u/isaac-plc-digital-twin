#!/usr/bin/env python3
"""
Unit tests for IsaacPlantBridge (isaac_plant.py) - Dual-Socket Modbus TCP version

Focus: contract rules R-03, R-07, R-08, R-09, R-25
- CRC-valid frames only refresh timestamps
- Freshness judged by monotonic clock (even when RX I/O thread is blocked)
- Blocking PLC states (FAULT/ESTOP/LOST) force hold
- Step limiting + discard of stale approved target + smooth recovery
- Dual-socket RX (_rx_loop) and TX (_tx_loop) separation + suction command
"""

import struct
import time
import zlib
import threading
from unittest.mock import patch
import numpy as np
import pytest

# ── Minimal stand-in so we can import without Omni / ROS ──────────────────
import sys
from types import ModuleType

for name in ("omni", "omni.usd", "omni.physx", "omni.timeline",
             "omni.physics", "omni.physics.tensors", "pxr", "pxr.UsdPhysics", "pxr.UsdGeom", "pxr.Sdf", "pxr.Gf", "pxr.Usd"):
    sys.modules[name] = ModuleType(name)
sys.modules["omni"].usd = sys.modules["omni.usd"]
sys.modules["omni"].physx = sys.modules["omni.physx"]
sys.modules["omni"].timeline = sys.modules["omni.timeline"]
sys.modules["omni"].physics = sys.modules["omni.physics"]
sys.modules["omni"].physics.tensors = sys.modules["omni.physics.tensors"]
for sub in ("UsdPhysics", "UsdGeom", "Sdf", "Gf", "Usd"):
    setattr(sys.modules["pxr"], sub, sys.modules[f"pxr.{sub}"])

# Mock stage traversal so importing isaac_plant does not fail on find_robot_root()

class _FakePrim:
    def HasAPI(self, _): return True
    def GetPath(self): return "/World/Robot"
    def IsValid(self): return False
    def IsValid(self): return False
class _FakeStage:
    def Traverse(self): return [_FakePrim()]
    def GetPrimAtPath(self, _): return _FakePrim()
    def GetPrimAtPath(self, _): return _FakePrim()
class _FakeContext:
    def get_stage(self): return _FakeStage()
sys.modules["pxr.Gf"].Vec3d = lambda *a: tuple(a)
sys.modules["pxr.UsdGeom"].GetStageMetersPerUnit = lambda _: 1.0

class _OldFakePrim:
    def HasAPI(self, _): return True
    def GetPath(self): return "/World/Robot"
    def IsValid(self): return False
class _FakeStage:
    def Traverse(self): return [_FakePrim()]
    def GetPrimAtPath(self, _): return _FakePrim()
class _FakeContext:
    def get_stage(self): return _FakeStage()
sys.modules["omni.usd"].get_context = lambda: _FakeContext()
sys.modules["pxr.UsdPhysics"].ArticulationRootAPI = object()
sys.modules["omni.timeline"].get_timeline_interface = lambda: type(
    "TL", (), {"get_timeline_event_stream": lambda self: type(
        "Stream", (), {"create_subscription_to_pop": lambda self, cb: None})()}
)()
sys.modules["omni.physx"].get_physx_interface = lambda: type(
    "PX", (), {"subscribe_physics_step_events": lambda self, cb: None}
)()

import isaac_plant_bridge as plant

# Stop the module-level background bridge started on import
plant.plant_bridge.stop()

# ── Helpers ───────────────────────────────────────────────────────────────
NUM_JOINTS = 6
DT_STEP = 0.020
MAX_STEP = plant.MAX_VEL_DEG_S * DT_STEP


class FakeModbusClient:
    def __init__(self):
        self._connected = False
        self.last_write = None
        self.read_fn = None

    def connect(self):
        self._connected = True

    def close(self):
        self._connected = False

    def read_input_registers_bytes(self, start_addr: int, count: int) -> bytes:
        if self.read_fn is not None:
            return self.read_fn(start_addr, count)
        return b"\x00" * (count * 2)

    def write_multiple_registers_bytes(self, start_addr: int, raw_bytes: bytes):
        self.last_write = (start_addr, bytes(raw_bytes))


def make_rx_frame(pos_deg, hb=1, flags=0x01, plc_state=5, suction_cmd=0, corrupt=False):
    """Build a 66-byte frame (33 Modbus registers) matching the plant's expected layout."""
    payload = struct.pack(">6diBBH", *pos_deg, hb, flags, plc_state, 0)
    crc = zlib.crc32(payload) & 0xFFFFFFFF
    if corrupt:
        crc ^= 0xDEADBEEF
    return payload + struct.pack(">I", crc) + b"\x00" * 4 + struct.pack(">H", suction_cmd)


def unpack_tx(buf):
    """Parse the 128-byte plant -> PLC feedback."""
    pos = struct.unpack(">6d", buf[0:48])
    vel = struct.unpack(">6d", buf[48:96])
    hb, flags = struct.unpack(">iB", buf[96:101])
    crc = struct.unpack(">I", buf[104:108])[0]
    return {
        "pos": np.array(pos),
        "vel": np.array(vel),
        "hb": hb,
        "flags": flags,
        "crc_ok": crc == (zlib.crc32(buf[:104]) & 0xFFFFFFFF),
    }


def run_one_rx_cycle(bridge, frame):
    """Execute a single iteration of _rx_loop with a mocked RX client."""
    rx_client = FakeModbusClient()
    rx_client.read_fn = lambda addr, cnt: frame
    bridge._client_rx = rx_client
    bridge._connected_rx = True

    def stop_after_one(_dt):
        bridge._running = False

    bridge._running = True
    with patch("time.sleep", side_effect=stop_after_one):
        bridge._rx_loop()


# ── Fixtures ─────────────────────────────────────────────────────────────
@pytest.fixture
def bridge():
    b = plant.IsaacPlantBridge(plc_ip="127.0.0.1")
    b._running = False
    b.actual_pos_deg = np.zeros(NUM_JOINTS)
    b.rx_target_deg = np.zeros(NUM_JOINTS)
    b.approved_pos_deg = np.zeros(NUM_JOINTS)
    b._initialized_pos = True
    yield b
    b.stop()

# ── Tests ────────────────────────────────────────────────────────────────
class TestCrcAndFreshness:
    def test_valid_frame_refreshes_timestamps_and_suction(self, bridge):
        now = time.monotonic()
        pos = np.array([10.0, -5.0, 0, 0, 0, 0])
        frame = make_rx_frame(pos, hb=42, flags=0x01, plc_state=5, suction_cmd=1)

        run_one_rx_cycle(bridge, frame)

        with bridge._lock:
            assert bridge._last_valid_rx_time >= now
            assert bridge._last_plc_hb == 42
            assert bridge._last_plc_hb_time >= now
            assert bridge._rx_axis_enable is True
            assert bridge._rx_plc_state == 5
            assert bridge._mb_suction_cmd is True
            np.testing.assert_allclose(bridge.rx_target_deg, pos)

    def test_corrupt_frame_does_not_refresh(self, bridge):
        """R-08: bad CRC must not update any liveness timestamp."""
        with bridge._lock:
            bridge._last_valid_rx_time = 100.0
            bridge._last_plc_hb_time = 100.0
            bridge._last_plc_hb = 10

        frame = make_rx_frame(np.zeros(6), hb=99, corrupt=True)
        run_one_rx_cycle(bridge, frame)

        with bridge._lock:
            assert bridge._last_valid_rx_time == 100.0
            assert bridge._last_plc_hb_time == 100.0
            assert bridge.crc_errors == 1

    def test_non_finite_rejected(self, bridge):
        pos = np.array([np.nan, 0, 0, 0, 0, 0])
        frame = make_rx_frame(pos, hb=1)
        run_one_rx_cycle(bridge, frame)
        with bridge._lock:
            assert bridge.crc_errors == 1


class TestCommandAllowed:
    def test_fresh_and_enabled(self, bridge):
        now = time.monotonic()
        with bridge._lock:
            bridge._last_valid_rx_time = now
            bridge._last_plc_hb_time = now
            bridge._rx_axis_enable = True
            bridge._rx_estop = False
            bridge._rx_plc_state = 5
            assert bridge.command_allowed_locked(now) is True

    def test_stale_rx_timeout(self, bridge):
        """R-07 / PLC_HB_TIMEOUT_S (80ms)"""
        now = time.monotonic()
        with bridge._lock:
            bridge._last_valid_rx_time = now - 0.120
            bridge._last_plc_hb_time = now
            bridge._rx_axis_enable = True
            bridge._rx_estop = False
            bridge._rx_plc_state = 5
            assert bridge.command_allowed_locked(now) is False

    def test_stale_hb_timeout(self, bridge):
        now = time.monotonic()
        with bridge._lock:
            bridge._last_valid_rx_time = now
            bridge._last_plc_hb_time = now - 0.120
            bridge._rx_axis_enable = True
            bridge._rx_estop = False
            bridge._rx_plc_state = 5
            assert bridge.command_allowed_locked(now) is False

    def test_blocking_states(self, bridge):
        """R-25: FAULT / ESTOP / LOST never follow targets."""
        now = time.monotonic()
        for st in (6, 7, 8):
            with bridge._lock:
                bridge._last_valid_rx_time = now
                bridge._last_plc_hb_time = now
                bridge._rx_axis_enable = True
                bridge._rx_estop = False
                bridge._rx_plc_state = st
                assert bridge.command_allowed_locked(now) is False, f"state {st}"

    def test_estop_or_disable(self, bridge):
        now = time.monotonic()
        with bridge._lock:
            bridge._last_valid_rx_time = now
            bridge._last_plc_hb_time = now
            bridge._rx_axis_enable = False
            bridge._rx_estop = False
            bridge._rx_plc_state = 5
            assert bridge.command_allowed_locked(now) is False

            bridge._rx_axis_enable = True
            bridge._rx_estop = True
            assert bridge.command_allowed_locked(now) is False


class TestStepLimitAndHold:
    def test_step_clamping_in_physics_step(self, bridge):
        """Approved target may move at most MAX_STEP_DEG per cycle."""
        target = np.array([50.0, 0, 0, 0, 0, 0])
        frame = make_rx_frame(target, hb=1, flags=0x01, plc_state=5)
        run_one_rx_cycle(bridge, frame)

        out_target = bridge.compute_physics_target(
            np.zeros(6), np.zeros(6), dt=DT_STEP
        )
        delta = out_target - bridge.actual_pos_deg
        assert np.all(np.abs(delta) <= MAX_STEP + 1e-9)
        assert out_target[0] == pytest.approx(MAX_STEP[0])

    def test_hold_on_blocking_discards_approved_and_recovers_smoothly(self, bridge):
        """R-25 & R-09: Hold on timeout, discard stale target, step smoothly on recovery."""
        actual = np.array([1.0, 2.0, 3.0, 4.0, 5.0, 6.0])
        with bridge._lock:
            bridge.rx_target_deg = np.array([10.0, 20.0, 30.0, 40.0, 50.0, 60.0])
            bridge.approved_pos_deg = np.array([10.0, 20.0, 30.0, 40.0, 50.0, 60.0])
            bridge._last_valid_rx_time = time.monotonic() - 1.0  # force stale

        # 1. During timeout: must hold actual pose and wipe old targets
        target_hold = bridge.compute_physics_target(actual, np.zeros(6), dt=DT_STEP)
        np.testing.assert_array_equal(target_hold, actual)
        with bridge._lock:
            np.testing.assert_array_equal(bridge.approved_pos_deg, actual)
            np.testing.assert_array_equal(bridge.rx_target_deg, actual)

        # 2. Link recovers with a distant target: must step by at most MAX_STEP
        distant = actual + 40.0
        frame = make_rx_frame(distant, hb=2, flags=0x01, plc_state=5)
        run_one_rx_cycle(bridge, frame)

        target_resume = bridge.compute_physics_target(actual, np.zeros(6), dt=DT_STEP)
        np.testing.assert_allclose(target_resume, actual + MAX_STEP)

    def test_blocked_io_thread_still_triggers_watchdog(self):
        """R-07: Physics step watchdog stops motion even if RX I/O thread hangs in read."""
        b = plant.IsaacPlantBridge(plc_ip="127.0.0.1")
        block_event = threading.Event()
        hb_counter = [0]

        def controlled_read(start_addr, count):
            if block_event.is_set():
                time.sleep(0.25)  # exceed PLC_HB_TIMEOUT_S (0.080s)
            hb_counter[0] += 1
            return make_rx_frame(
                np.array([30.0, 0, 0, 0, 0, 0]), hb=hb_counter[0], flags=0x01, plc_state=5
            )

        def make_fake_client(timeout=0.12):
            c = FakeModbusClient()
            c.read_fn = controlled_read
            return c

        b.compute_physics_target(np.zeros(6), np.zeros(6), dt=DT_STEP)
        with patch.object(b, "_make_client", side_effect=make_fake_client):
            b.start()
            try:
                # Wait for initial healthy exchange
                time.sleep(0.05)
                actual = np.zeros(6)
                t1 = b.compute_physics_target(actual, np.zeros(6), dt=DT_STEP)
                assert t1[0] > 0.0  # moving initially

                # Hang the RX I/O thread
                block_event.set()
                time.sleep(0.12)  # > 80ms watchdog

                t2 = b.compute_physics_target(actual, np.zeros(6), dt=DT_STEP)
                np.testing.assert_array_equal(t2, actual)  # held at actual despite hung RX
            finally:
                block_event.clear()
                b.stop()


class TestFeedbackTx:
    def test_feedback_crc_and_flags(self, bridge):
        pos = np.linspace(0, 5, 6)
        vel = np.linspace(0, 1, 6)
        bridge.plant_ready = True
        bridge.plant_fault = False
        bridge.plant_homed = True
        bridge.plant_hw_estop = False
        bridge.push_encoder_from_physics(pos, vel, now=time.monotonic())

        tx_client = FakeModbusClient()
        bridge._client_tx = tx_client
        bridge._connected_tx = True

        def stop_after_one(_dt):
            bridge._running = False

        bridge._running = True
        with patch("time.sleep", side_effect=stop_after_one):
            bridge._tx_loop()

        assert tx_client.last_write is not None
        start_addr, buf = tx_client.last_write
        assert start_addr == 36
        assert len(buf) == 128

        parsed = unpack_tx(buf)
        assert parsed["crc_ok"]
        assert parsed["flags"] & 0x01
        assert parsed["flags"] & 0x04
        assert not (parsed["flags"] & 0x02)
        np.testing.assert_allclose(parsed["pos"], pos)


class TestLinkDown:
    def test_mark_link_down_clears_state(self, bridge):
        with bridge._lock:
            bridge._last_valid_rx_time = 123.0
            bridge._last_plc_hb = 99
            bridge._rx_axis_enable = True
            bridge._rx_estop = True

        bridge._mark_link_down()

        with bridge._lock:
            assert bridge._last_valid_rx_time == 0.0
            assert bridge._last_plc_hb is None
            assert bridge._rx_axis_enable is False
            assert bridge._rx_estop is False


if __name__ == "__main__":
    pytest.main([__file__, "-v", "--tb=short"])
