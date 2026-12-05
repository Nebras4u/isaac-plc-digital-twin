# Automated Verification & Fault-Injection Test Suite (`test/`)

This directory contains **26 automated unit and contract tests** (13 C++ GTest cases + 13 Python pytest cases) that validate the deterministic real-time executor, wire protocol integrity, and Isaac Sim plant safety rules without requiring live PLC hardware or a running simulation.

---

## 1. Test Suite Structure

```text
robot_supervised_control/
├── isaac_plant.py                        # Isaac Sim physical plant bridge under test
└── test/
    ├── README.md                         # This test execution guide
    ├── test_supervisor_protocol.cpp      # 3 GTest cases: Protocol v2 framing & bit-flip CRC32
    ├── test_rt_executor.cpp              # 10 GTest cases: RT/IO threads, fail-closed guards & mocks
    └── test_isaac_plant.py               # 13 pytest cases: Plant watchdog, step-limiter & hold states
```

---

## 2. Running C++ Real-Time & Protocol Tests (`GTest` via `colcon test`)

### A. `test_supervisor_protocol.cpp` (3 Tests)
* **`RoundTripProposalV2` & `RoundTripFeedbackV2`:** Verifies Big-Endian serialization/deserialization of `u32 proposal_id`, `u16 session_id`, and `version = 2` across `DB100` (72B) and `DB101` (192B).
* **`DetectEverySingleBitFlipProposal`:** Corrupts every individual byte across the 68-byte proposal payload to guarantee 100% IEEE 802.3 CRC32 error detection.

### B. `test_rt_executor.cpp` (10 Tests)
Uses an in-memory `MockTransport` to inject faults deterministically:
* **`ThreeConsecutiveCrcErrorsForceSafeProposal`:** Verifies fail-safe fallback (`flags = 0`, `Idle`) after 3 consecutive corrupted feedback frames.
* **`NonFiniteFeedbackForcesSafeProposal`:** Ensures `NaN`/`Inf` joint feedback immediately drops `axis_enable`.
* **`ReconnectNeverSendsFrameFromPreviousSession`:** Confirms every TCP reconnect generates a unique `session_id` with zero cross-session frame leakage.
* **`FrozenHeartbeatStopsEnable` & `StaleCommandDropsEnable`:** Validates `100 ms` watchdog timeouts for both PLC heartbeat and ROS 2 controller manager commands.
* **`EstopRequestIsForwardedEvenWhenStaleAndLinkDegraded`:** Enforces safety contract rule **R-04** (active E-Stop requests are never dropped even if stale or degraded).
* **`ZeroStepBudgetFailsClosed`:** Enforces fail-closed protection when `max_step_deg == 0`.
* **`SessionEchoGateBlocksEnableUntilPlcEchoes` & `SessionEchoGateOpensWhenPlcEchoes`:** Verifies session handshake gating when `require_session_echo = true`.
* **`ConfigureRejectsTransportTimeoutsAboveHalfHeartbeat`:** Ensures transport socket timeouts never exceed half the heartbeat deadline.

### Execution Commands
```bash
cd /workspace/robot_supervised_control
source /opt/ros/jazzy/setup.bash

# Build package and test binaries
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release

# Run all C++ GTest suites with live console output
colcon test --event-handlers console_direct+
```
* **Expected Result:** `100% tests passed, 0 tests failed out of 2` (`13/13` GTest cases passed in ~`2.5s`).

---

## 3. Running Isaac Sim Plant Bridge Tests (`pytest`)

### `test_isaac_plant.py` (13 Tests)
Mocks `omni.*`, `pxr.*`, and `snap7` modules to verify `IsaacPlantBridge` contract rules (**R-03, R-07, R-08, R-09, R-25**):
* **`TestCrcAndFreshness` (3 Tests):** Confirms only CRC-valid, finite frames refresh monotonic liveness timestamps.
* **`TestCommandAllowed` (5 Tests):** Validates `150 ms` heartbeat expiration, E-Stop/enable flags, and hard motion blocking during PLC states `FAULT (6)`, `ESTOP (7)`, and `LOST (8)`.
* **`TestStepLimitAndHold` (3 Tests):** Verifies per-tick `MAX_VEL_DEG_S * dt` clamping, target wiping on timeout, and immediate position hold even if the background I/O thread blocks inside `db_read()`.
* **`TestFeedbackTx` & `TestLinkDown` (2 Tests):** Validates `128-byte` `DB39` feedback framing, `physics_alive` readiness flag, and state clearing on disconnect.

### Execution Commands
```bash
cd /workspace/robot_supervised_control

# Run all 13 Python contract tests
PYTHONPATH=/workspace/robot_supervised_control pytest test/test_isaac_plant.py -v --tb=short
```
* **Expected Result:** `13 passed in ~0.50s`.
