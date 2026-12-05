#!/usr/bin/env python3
"""
Unit tests for IsaacPlantBridge (isaac_plant.py)

Focus: contract rules R-03, R-07, R-08, R-09, R-25
- CRC-valid frames only refresh timestamps
- Freshness judged by monotonic clock (even when I/O thread is blocked)
- Blocking PLC states (FAULT/ESTOP/LOST) force hold
- Step limiting + discard of stale approved target + smooth recovery
"""

import struct
import time
import zlib
import threading
from unittest.mock import patch
import numpy as np
import pytest

# ── Minimal stand-in so we can import without Omni / Snap7────────────────
import sys
from types import ModuleType

snap7_mod = ModuleType("snap7")
class FakeClient:
    def __init__(self):
        self._connected = False
        self._params = {}
    def set_param(self, param, value):
        self._params[param] = value
    def connect(self, ip, rack, slot):
        self._connected = True
    def get_connected(self):
        return self._connected
    def disconnect(self):
        self._connected = False
    def destroy(self):
        pass
    def db_read(self, db, start, size):
        return b"\x00" * size
    def db_write(self, db, start, data):
        self.last_write = (db, start, bytes(data))
snap7_mod.Client = FakeClient
sys.modules["snap7"] = snap7_mod

for name in ("omni", "omni.usd", "omni.physx", "omni.timeline",
             "omni.physics", "omni.physics.tensors", "pxr", "pxr.UsdPhysics"):
    sys.modules[name] = ModuleType(name)
sys.modules["omni"].usd = sys.modules["omni.usd"]
sys.modules["omni"].physx = sys.modules["omni.physx"]
sys.modules["omni"].timeline = sys.modules["omni.timeline"]
sys.modules["omni"].physics = sys.modules["omni.physics"]
sys.modules["omni.physics"].tensors = sys.modules["omni.physics.tensors"]
sys.modules["pxr"].UsdPhysics = sys.modules["pxr.UsdPhysics"]

# Mock stage traversal so importing isaac_plant does not fail on find_robot_root()
class _FakePrim:
    def HasAPI(self, _): return True
    def GetPath(self): return "/World/Robot"
class _FakeStage:
    def Traverse(self): return [_FakePrim()]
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

import isaac_plant as plant

# Stop the module-level background bridge started on import
plant.plant_bridge.stop()

# ── Helpers ───────────────────────────────────────────────────────────────
NUM_JOINTS = 6
MAX_STEP = plant.MAX_VEL_DEG_S * plant.CYCLE_PERIOD_S


def make_rx_frame(pos_deg, hb=1, flags=0x01, plc_state=5, corrupt=False):
    """Build a 64-byte frame matching the plant's expected layout."""
    payload = struct.pack(">6diBBH", *pos_deg, hb, flags, plc_state, 0)
    crc = zlib.crc32(payload) & 0xFFFFFFFF
    if corrupt:
        crc ^= 0xDEADBEEF
    return payload + struct.pack(">I", crc) + b"\x00" * 4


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


# ── Fixtures ─────────────────────────────────────────────────────────────
@pytest.fixture
def bridge():
    b = plant.IsaacPlantBridge(plc_ip="127.0.0.1")
    b._running = False
    b.connected = True
    b.client = FakeClient()
    b.actual_pos_deg = np.zeros(NUM_JOINTS)
    b.rx_target_deg = np.zeros(NUM_JOINTS)
    b.approved_pos_deg = np.zeros(NUM_JOINTS)
    b._initialized_pos = True
    yield b
    b.stop()


# ── Tests ────────────────────────────────────────────────────────────────
class TestCrcAndFreshness:
    def test_valid_frame_refreshes_timestamps(self, bridge):
        now = time.monotonic()
        pos = np.array([10.0, -5.0, 0, 0, 0, 0])
        frame = make_rx_frame(pos, hb=42, flags=0x01, plc_state=5)

        with patch.object(bridge.client, "db_read", return_value=frame):
            bridge._exchange_data()

        with bridge._lock:
            assert bridge._last_valid_rx_time >= now
            assert bridge._last_plc_hb == 42
            assert bridge._last_plc_hb_time >= now
            assert bridge._rx_axis_enable is True
            assert bridge._rx_plc_state == 5
            np.testing.assert_allclose(bridge.rx_target_deg, pos)

    def test_corrupt_frame_does_not_refresh(self, bridge):
        """R-08: bad CRC must not update any liveness timestamp."""
        with bridge._lock:
            bridge._last_valid_rx_time = 100.0
            bridge._last_plc_hb_time = 100.0
            bridge._last_plc_hb = 10

        frame = make_rx_frame(np.zeros(6), hb=99, corrupt=True)
        with patch.object(bridge.client, "db_read", return_value=frame):
            bridge._exchange_data()

        with bridge._lock:
            assert bridge._last_valid_rx_time == 100.0
            assert bridge._last_plc_hb_time == 100.0
            assert bridge.crc_errors == 1

    def test_non_finite_rejected(self, bridge):
        pos = np.array([np.nan, 0, 0, 0, 0, 0])
        frame = make_rx_frame(pos, hb=1)
        with patch.object(bridge.client, "db_read", return_value=frame):
            bridge._exchange_data()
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
        """R-07 / T_plc_live_plant"""
        now = time.monotonic()
        with bridge._lock:
            bridge._last_valid_rx_time = now - 0.200
            bridge._last_plc_hb_time = now
            bridge._rx_axis_enable = True
            bridge._rx_estop = False
            bridge._rx_plc_state = 5
            assert bridge.command_allowed_locked(now) is False

    def test_stale_hb_timeout(self, bridge):
        now = time.monotonic()
        with bridge._lock:
            bridge._last_valid_rx_time = now
            bridge._last_plc_hb_time = now - 0.200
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

        with patch.object(bridge.client, "db_read", return_value=frame):
            bridge._exchange_data()

        out_target = bridge.compute_physics_target(
            np.zeros(6), np.zeros(6), dt=plant.CYCLE_PERIOD_S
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
        target_hold = bridge.compute_physics_target(actual, np.zeros(6), dt=plant.CYCLE_PERIOD_S)
        np.testing.assert_array_equal(target_hold, actual)
        with bridge._lock:
            np.testing.assert_array_equal(bridge.approved_pos_deg, actual)
            np.testing.assert_array_equal(bridge.rx_target_deg, actual)

        # 2. Link recovers with a distant target: must step by at most MAX_STEP
        distant = actual + 40.0
        frame = make_rx_frame(distant, hb=2, flags=0x01, plc_state=5)
        with patch.object(bridge.client, "db_read", return_value=frame):
            bridge._exchange_data()

        target_resume = bridge.compute_physics_target(actual, np.zeros(6), dt=plant.CYCLE_PERIOD_S)
        np.testing.assert_allclose(target_resume, actual + MAX_STEP)

    def test_blocked_io_thread_still_triggers_watchdog(self):
        """R-07: Physics step watchdog stops motion even if I/O thread hangs in db_read."""
        b = plant.IsaacPlantBridge(plc_ip="127.0.0.1")
        block_event = threading.Event()
        hb_counter = [0]

        def controlled_db_read(db, start, size):
            if block_event.is_set():
                time.sleep(0.35)  # exceed PLC_HB_TIMEOUT_S (0.150s)
            hb_counter[0] += 1
            return make_rx_frame(
                np.array([30.0, 0, 0, 0, 0, 0]), hb=hb_counter[0], flags=0x01, plc_state=5
            )

        fake_client = FakeClient()
        fake_client.db_read = controlled_db_read

        b.compute_physics_target(np.zeros(6), np.zeros(6), dt=plant.CYCLE_PERIOD_S)
        with patch.object(b, "_make_client", return_value=fake_client):
            b.start()
            try:
                # Wait for initial healthy exchange
                time.sleep(0.06)
                actual = np.zeros(6)
                t1 = b.compute_physics_target(actual, np.zeros(6), dt=plant.CYCLE_PERIOD_S)
                assert t1[0] > 0.0  # moving initially

                # Hang the I/O thread
                block_event.set()
                time.sleep(0.20)  # > 150ms watchdog

                t2 = b.compute_physics_target(actual, np.zeros(6), dt=plant.CYCLE_PERIOD_S)
                np.testing.assert_array_equal(t2, actual)  # held at actual despite hung I/O
            finally:
                block_event.clear()
                b.stop()


class TestFeedbackTx:
    def test_feedback_crc_and_flags(self, bridge):
        bridge.actual_pos_deg = np.linspace(0, 5, 6)
        bridge.actual_vel_deg_s = np.linspace(0, 1, 6)
        bridge.plant_ready = True
        bridge.plant_fault = False
        bridge.plant_homed = True
        bridge.plant_hw_estop = False
        bridge.compute_physics_target(bridge.actual_pos_deg, bridge.actual_vel_deg_s, dt=plant.CYCLE_PERIOD_S)

        frame = make_rx_frame(np.zeros(6), hb=1)
        with patch.object(bridge.client, "db_read", return_value=frame):
            bridge._exchange_data()

        assert hasattr(bridge.client, "last_write")
        db, start, buf = bridge.client.last_write
        assert db == plant.DB_TO_PLC
        assert start == 0
        assert len(buf) == 128

        parsed = unpack_tx(buf)
        assert parsed["crc_ok"]
        assert parsed["flags"] & 0x01
        assert parsed["flags"] & 0x04
        assert not (parsed["flags"] & 0x02)
        np.testing.assert_allclose(parsed["pos"], bridge.actual_pos_deg)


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
