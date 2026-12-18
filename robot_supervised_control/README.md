# Isaac Digital Twin — Vendor-Neutral Platform

[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.CONCEPT_DOI.svg)](https://doi.org/10.5281/zenodo.23312010)
[![License](https://img.shields.io/badge/License-Apache%202.0-blue.svg)](LICENSE)
[![Status](https://img.shields.io/badge/Status-Active-brightgreen)](CHANGELOG.md)
[![Tests](https://img.shields.io/badge/Tests-90%20pytest%20%2B%209%20standalone-success)](#testing)
[![ORCID](https://img.shields.io/badge/ORCID-0009--0001--2333--1502-a6ce39?logo=orcid&logoColor=white)](https://orcid.org/0009-0001-2333-1502)

---

## Demo

[![Vendor-Neutral Robot Control — ROS 2 proposes, PLC decides (Isaac Sim + Isaac Lab)](https://img.youtube.com/vi/ttbR9EkX9FE/maxresdefault.jpg)](https://youtu.be/ttbR9EkX9FE)

▶️ [**Watch the full demo on YouTube**](https://youtu.be/ttbR9EkX9FE) — *Vendor-Neutral Robot Control: ROS 2 proposes, PLC decides | Isaac Sim + Isaac Lab* (Nebras Automation, Dec 2026).

The video walks through the closed-loop end-to-end: a Cartesian or joint-space
target enters the `RobotCartesianRtController`, is planned with **OPW IK +
Ruckig**, is validated and latched by `RobotSupervisorSystem`, crosses the
Snap7 link as a **Protocol v2 `DB100`** frame, is supervised by
`FB_RobotSupervisor` on the **S7-1500T**, and is executed by the
**Isaac Sim** plant bridge via `DB37` / `DB39`.

---

# robot_supervised_control — Industrial-Grade Deterministic Safety Supervision for a 6-DOF KR210 Manipulator (Protocol v2)

A **deterministic, safety-supervised control architecture** for a 6-DOF **KR210** industrial manipulator. The system enforces **Defense in Depth** across decoupled layers, each running deterministically at **50 Hz (20 ms cycle)**, and follows a strict **"ROS 2 proposes — the PLC decides — the plant executes"** philosophy.

> ⚠️ **Safety Notice:** This software is a **research / digital-twin / HIL platform**, **not** a certified safety function. See `docs/FAILURE_MODE_ANALYSIS.md` and the *Functional Safety Boundary* section below before any physical deployment.

---

## 1. System Architecture

The system is composed of five cooperating layers:

```
┌──────────────────────────────────────────────────────────────────────────┐
│  Operator / Planner / AI policy                                          │
│     geometry_msgs/PoseStamped  →  ~/target_pose      (Cartesian)         │
│     std_msgs/Float64MultiArray →  ~/target_joints    (joint space)       │
└───────────────────────────────┬──────────────────────────────────────────┘
                                │ validate (frame, age, finite, quaternion, limits)
                                ▼
┌──────────────────────────────────────────────────────────────────────────┐
│  RobotCartesianRtController   (ros2_control ControllerInterface)         │
│   • IK (OPW analytic, closest solution)                                  │
│   • Ruckig online trajectory generator (jerk-limited)                    │
│   • Safety gate: comm_ok ∧ plc_state ∈ {Ready,Running} ∧ axis_enable     │
│   • Holds + discards stale commands whenever motion is not allowed       │
└───────────────────────────────┬──────────────────────────────────────────┘
                                │ joint position commands (rad)
                                ▼
┌──────────────────────────────────────────────────────────────────────────┐
│  RobotSupervisorSystem        (ros2_control SystemInterface — Proposer)  │
│   • Latched request state machine (ReqState)                             │
│   • R-12: mandatory axis_enable falling edge after any latched stop      │
│   • R-04: degraded-link E-Stop pass-through                              │
│   • Full lifecycle hooks (on_activate / on_deactivate / on_cleanup /      │
│     on_error / on_shutdown)                                              │
│   • Exports safety & diagnostic state interfaces                         │
└───────────────────────────────┬──────────────────────────────────────────┘
                                │ CommandSnapshot via lock-free triple buffer
                                ▼
┌──────────────────────────────────────────────────────────────────────────┐
│  RtExecutor   (dual-thread engine)                                       │
│   • rt_loop(): deterministic compute @ 20 ms, SCHED_FIFO, mlockall,      │
│     zero blocking syscalls — CRC32 + version + heartbeat + session echo  │
│   • io_loop(): isolated Snap7 TCP I/O with exponential reconnect backoff │
│   • SPSC triple buffers eliminate mutex priority inversion               │
└───────────────────────────────┬──────────────────────────────────────────┘
                                │ DB100 (72 B, proposal) / DB101 (192 B, feedback)
                                ▼
┌──────────────────────────────────────────────────────────────────────────┐
│  Siemens S7-1500 PLC  (PLCSIM Advanced OB30 — Pure Safety Supervisor)    │
│   • FB_RobotSupervisor: CRC32, version, session, liveness, soft limits,  │
│     step budgets, latched state machine (BOOT…RUNNING, FAULT/ESTOP/LOST) │
│   • No Technology Objects / kinematics — pure supervisor                 │
└───────────────────────────────┬──────────────────────────────────────────┘
                                │ DB37 (64 B, approved) / DB39 (128 B, feedback)
                                ▼
┌──────────────────────────────────────────────────────────────────────────┐
│  NVIDIA Isaac Sim  (isaac_plant_bridge_full.py — Physical Plant)         │
│   • Executes approved targets via omni.physics.tensors                   │
│   • Monotonic 150 ms watchdog inside on_physics_step() (R-07)            │
│   • Blocks on PLC states {6,7,8} (R-25), wipes stale targets (R-09)      │
│   • plant_heartbeat advances only while physics is actively stepping     │
└──────────────────────────────────────────────────────────────────────────┘
```

![S7-1500T ↔ ROS2 ↔ Isaac Sim Architecture and latency budget](https://raw.githubusercontent.com/Nebras4u/isaac-plc-digital-twin/main/robot_supervised_control/docs/images/vendor_neutral_ai_multi_robot_overview_v2.png)

▶️ [Architecture walkthrough — same video as the Demo above](https://youtu.be/ttbR9EkX9FE)

---

## 2. End-to-End Execution Workflow (20 ms Loop)

Every **20 milliseconds**, a single motion command travels through the following strict stages:

1. **Controller (`RobotCartesianRtController::update()`)** — runs in the controller-manager RT loop:
   - Reads safety state interfaces (`comm_ok`, `plc_state`, `plc_axis_enable`).
   - **Safety gate:** if any of the three is not satisfied, it holds, discards pending commands, and re-syncs internal trajectory state to the measured robot state.
   - Otherwise it takes a joint-space or Cartesian target, runs **IK** (with the current planned position as seed), re-validates limits (defense in depth), and steps **Ruckig** one period.
   - Commands are written to `<joint>/position` command interfaces.

2. **Supervisor (`RobotSupervisorSystem::write()`)** — Proposer side:
   - Checks for `NaN`/`Inf`, evaluates a **latched request state machine (`ReqState`)** to lock E-Stop requests.
   - Requires an explicit **falling edge on `axis_enable` (Rule R-12)** after any latched stop/fault/loss.
   - Validates state transitions against `last_known_plc_state_`, increments the 32-bit `proposal_id_` on changes `> 0.001°`, and writes the snapshot into `cmd_buffer_`.
   - **Degraded-Link E-Stop Pass-Through (Rule R-04):** even when `comm_ok_ == false`, active or latched E-Stop requests are forwarded unconditionally to `RtExecutor`.

3. **Real-Time Thread (`RtExecutor::rt_loop()`)**:
   - Wakes every `20 ms` (`SCHED_FIFO`, CPU-pinned, `mlockall`) with **zero network or OS blocking calls**.
   - Reads the latest PLC feedback frame from `rx_mailbox_`, verifies `CRC32`, `version == 2`, heartbeat freshness (`< 100 ms`), optional `session_echo_ok`, and joint velocity / tracking error against `max_vel_rad_s`.
   - Applies a **fail-closed step guard**: if `max_step_rad` is invalid or `<= 0`, `flags` are cleared and `state_request` is forced to `Idle`.
   - Encodes a **72-byte Big-Endian packet (`DB100`, Protocol v2)** with `seq`, `hb_echo`, `u32 proposal_id`, `u16 session_id`, and `CRC32` into `tx_mailbox_`.

4. **I/O Thread (`RtExecutor::io_loop()`)**:
   - Manages Snap7 TCP connection (`Cli_ConnectTo`) with exponential reconnect backoff (`100 ms` → `2000 ms`) and generates a fresh random `session_id` on every new connection (prevents cross-session frame leakage).
   - Reads **`DB101` (192 B)** into `rx_mailbox_`, writes **`DB100` (72 B)** from `tx_mailbox_`.

5. **PLC Supervision (`FB_RobotSupervisor` in `OB30`)**:
   - Increments `plc_heartbeat`, deserializes `DB100` and `DB39`, verifies `CRC32` and `version == 2`.
   - Resets `lastRosSeq` automatically when `DB100.session_id` changes, monitors liveness (`≤ 200 ms` for ROS `seq` and plant heartbeat).
   - Evaluates the latched state machine (`BOOT → COMM_WAIT → IDLE → ENABLING → READY → RUNNING`, plus latched `FAULT (6)`, `ESTOP (7)`, `LOST (8)`).
   - Enforces **Directional Soft-Limit Recovery** and step budgets. On `rejectMask == 0`, sets `decision = 1 (Accepted)` and copies `proposed_pos_deg` into **`DB37` (`approved_pos_deg`)**.

6. **Plant Execution (`IsaacPlantBridge` in Isaac Sim)**:
   - Background thread reads **`DB37` (64 B)** at 50 Hz, verifies `CRC32` and finiteness (**R-08: corrupt frames never refresh timestamps**).
   - Updates targets only when `axis_enable` is active, `estop` is false, and `plc_state ∉ {6, 7, 8}` (**R-25**).
   - Inside `on_physics_step()`, evaluates monotonic liveness (`< 150 ms`, **R-07**), clamps per-tick steps to `MAX_VEL_DEG_S * dt`, wipes stale targets on timeout (**R-09**), and commands the first 6 DOFs via `ArticulationView::set_dof_position_targets`.
   - Packs actual positions and velocities into **`DB39` (128 B)** with `plant_heartbeat` (advancing only while physics steps are running within `PHYSICS_STALE_S = 100 ms`) and `CRC32`, then writes it back to the PLC.

7. **Supervisor (`RobotSupervisorSystem::read()` + Diagnostics)**:
   - Publishes fresh joint states to `/joint_states` (reporting `kPlcStateUnknown = -1.0` and zeroed velocities on link loss).
   - Updates safety & diagnostic state interfaces (see §7).
   - A background `diag_loop` emits state-transition warnings and guard trips to the ROS 2 log.

---

## 3. Repository Layout

```
robot_supervised_control/
├── CMakeLists.txt
├── package.xml
├── plugin_description.xml              # pluginlib export for ros2_control
├── README.md
│
├── include/
│   ├── opw_kinematics/                 # Vendored OPW analytic IK library
│   │   ├── opw_io.h
│   │   ├── opw_kinematics.h
│   │   ├── opw_kinematics_impl.h
│   │   ├── opw_macros.h
│   │   ├── opw_parameters.h
│   │   ├── opw_parameters_examples.h
│   │   └── opw_utilities.h
│   └── robot_supervised_control/
│       ├── mock_plc_transport.hpp      # MockTransport (also mirrored in test/)
│       ├── plc_bridge.hpp
│       ├── plc_transport.hpp           # Abstract transport interface (mock-injectable)
│       ├── robot_cartesian_rt_controller.hpp
│       ├── robot_kinematics.hpp        # OPW wrapper + TCP offset + joint-limit filter
│       ├── robot_supervisor_system.hpp # ros2_control SystemInterface (Proposer)
│       ├── rt_executor.hpp             # Dual-thread engine (rt_loop + io_loop)
│       ├── spsc_triple_buffer.hpp      # Wait-free SPSC triple buffer
│       └── supervisor_protocol.hpp     # Protocol v2 framing, Big-Endian, CRC32
│
├── src/
│   ├── plc_bridge.cpp                  # Snap7 C-API wrapper, exponential reconnect backoff
│   ├── robot_cartesian_rt_controller.cpp
│   ├── robot_supervisor_system.cpp
│   ├── rt_executor.cpp
│   ├── send_wcs_goal.cpp               # Helper node: publish a WCS pose goal
│   └── supervisor_protocol.cpp
│
├── test/
│   ├── README.md
│   ├── mock_plc_transport.hpp          # (duplicate of include/…/mock_plc_transport.hpp)
│   ├── test_cartesian_controller.cpp   # GTest: controller gates, IK rejection, Ruckig
│   ├── test_robot_kinematics.cpp       # GTest: FK/IK round-trip, closest-solution
│   ├── test_robot_supervisor_system.cpp# GTest: write() state machine, R-04, R-12
│   ├── test_rt_executor.cpp            # GTest: CRC/NaN/session/HB/stale/E-Stop (MockTransport)
│   ├── test_supervisor_protocol.cpp    # GTest: Protocol v2 BE round-trip, CRC32 bit-flip
│   └── test_isaac_plant.py             # pytest: R-07/R-08/R-09/R-25 contracts
│
├── config/
│   ├── controllers.yaml                # ros2_control controller configuration
│   ├── test_controllers.yaml
│   ├── robot_6dof_hw.xacro             # <ros2_control> hardware block
│   └── robot_6dof_test.urdf.xacro
│
├── launch/
│   └── test_supervisor.launch.py
│
├── docs/
│   ├── FAILURE_MODE_ANALYSIS.md        # FMEA / safety-boundary documentation
│   └── images/
│       └── vendor_neutral_ai_multi_robot_overview_v2.png
│
├── plc/
│   └── plcscl.txt                      # FB_RobotSupervisor SCL source (TIA Portal)
│
├── kuka_kr210/                         # KR210 asset package (unchanged name)
│   ├── meshes/kr210l150/
│   │   ├── collision/*.stl
│   │   └── visual/*.dae
│   ├── urdf/
│   │   ├── kr210l150_fixed/
│   │   │   ├── configuration/*.usd
│   │   │   └── kr210l150_fixed.usd
│   │   ├── kr210_with_gripper.urdf
│   │   └── kr210_with_gripper.xacro
│   ├── rollers_conveyor.usd
│   ├── rollers_group_01.urdf
│   ├── rollers_group_01.urdf.xacro
│   ├── suction_gripper.urdf
│   └── suction_gripper.xacro
│
├── isaac_plant_bridge_full.py          # Isaac Sim plant bridge (DB37/DB39 I/O)
├── wcs_gui.py                          # Operator GUI
└── nebras.usd                          # Isaac Sim scene file
```

---

## 4. Protocol v2 Binary Wire Contract

All multi-byte fields are **Big-Endian**. CRC is **IEEE 802.3 CRC32**.

### A. `DB100` — `DB_ROS_Proposal` (72 Bytes, CRC32 over bytes 0..67)

| Offset | Size | Field | Type |
|-------:|-----:|:------|:-----|
| 0 | 48 | `proposed_pos_deg[6]` | 6 × Float64 (LReal) |
| 48 | 4 | `seq` | UInt32 (DWord) |
| 52 | 4 | `hb_echo` | Int32 (DInt) |
| 56 | 4 | `proposal_id` | UInt32 (UDInt) |
| 60 | 2 | `state_request` | UInt16 (Word) |
| 62 | 1 | `flags` (Bit0: Enable, Bit1: E-Stop, Bit2: Proposal Valid) | UInt8 |
| 63 | 1 | `version` = `2` | UInt8 |
| 64 | 2 | `session_id` (random per TCP session) | UInt16 (UInt) |
| 66 | 2 | `reserved` | UInt16 (Word) |
| 68 | 4 | `crc` | UInt32 (DWord) |

### B. `DB101` — `DB_PLC_Feedback` (192 Bytes, CRC32 over bytes 0..171)

| Offset | Size | Field | Type |
|-------:|-----:|:------|:-----|
| 0 | 48 | `actual_pos_deg[6]` | 6 × Float64 |
| 48 | 48 | `actual_vel_deg_s[6]` | 6 × Float64 |
| 96 | 4 | `plc_heartbeat` | Int32 |
| 100 | 6 | `plc_state`, `decision`, `reject_reason` | 3 × UInt16 |
| 106 | 2 | `pad1` (even alignment) | UInt16 |
| 108 | 4 | `ack_proposal_id` | UInt32 |
| 112 | 4 | `ack_seq` | UInt32 |
| 116 | 1 | `plc_flags` (Bit0 AxisEnable, Bit1 EstopActive, Bit2 RosAlive, Bit4 PlantFault, Bit5 PlantReady) | UInt8 |
| 117 | 1 | `version` = `2` | UInt8 |
| 118 | 2 | `session_id` (echoed from `DB100`) | UInt16 |
| 120 | 48 | `max_step_deg[6]` | 6 × Float64 |
| 168 | 4 | `max_vel_deg_s` | Float32 |
| 172 | 4 | `crc` | UInt32 |
| 176 | 16 | Trailing DB padding | — |

The **plant-facing** DBs (`DB37` approved targets = 64 B, `DB39` plant feedback = 128 B) are implemented in `isaac_plant_bridge_full.py` and mirrored in the PLC project.

The SCL source for `FB_RobotSupervisor` is provided in `plc/plcscl.txt`.

---

## 5. Safety Model & Latched Interlocks

The supervisor enforces **latched fail-safe transitions** across all layers.

| Rule | Layer | Description |
|:----:|:-----:|:------------|
| **R-04** | ROS 2 | Degraded-link E-Stop pass-through: active/latched E-Stop requests are forwarded even when `comm_ok_ == false`. |
| **R-07** | Isaac Sim | Monotonic liveness watchdog (`< 150 ms`) runs inside `on_physics_step()`, independent of I/O thread stalls. |
| **R-08** | Isaac Sim | Corrupt frames never refresh timestamps (no "recovery by corruption"). |
| **R-09** | Isaac Sim | Stale targets wiped on timeout; smooth post-recovery stepping. |
| **R-12** | ROS 2 | Mandatory `axis_enable` **falling edge** after any latched fault/stop/loss. |
| **R-25** | Isaac Sim | Blocking PLC states `{6, 7, 8}` (FAULT / ESTOP / LOST) force position hold and wipe stale targets. |

### Directional Soft-Limit Recovery
The PLC prevents any outward excursion beyond `SoftLimMin` / `SoftLimMax` (`rej = SOFT_LIMIT`) while **permitting inward recovery** commands back into the safe envelope.

### Latched E-Stop & Comm-Loss — 4-Step Operator Recovery
Any E-Stop trigger or heartbeat timeout immediately drops `axis_enable` and locks the PLC state machine. Reconnecting the network or releasing E-Stop **never** resumes motion automatically. An explicit sequence is required:

1. `safety/axis_enable = 0.0` (falling-edge interlock R-12)
2. `safety/reset = 1.0`
3. `safety/reset = 0.0`
4. `safety/axis_enable = 1.0`

---

## 6. Configuration

### 6.1 `RobotSupervisorSystem` (hardware parameters in `ros2_control` xacro / URDF)

| Parameter | Default | Notes |
|:----------|:--------|:------|
| `production_mode` | `false` | Enforces strict safety profile (requires `fail_on_comm_loss=true` and explicit soft limits). |
| `fail_on_comm_loss` | `true` | Return `ERROR` after `comm_loss_tolerance_s` without a valid link. |
| `comm_loss_tolerance_s` | `0.200` | Grace window before hard failure. |
| `require_session_echo` | `false` | Gate on echoed `session_id` in `DB101`. |
| `enable_rt` / `require_rt` | `false` | `require_rt` verifies `/sys/kernel/realtime` (PREEMPT_RT). |
| `rt_priority` | `80` | SCHED_FIFO priority. |
| `rt_cpu_core` | `2` | RT thread CPU pinning. |
| `period_s` | `0.020` | 50 Hz control cycle. |
| `hb_timeout_s` | `0.100` | PLC heartbeat freshness. |
| `cmd_stale_timeout_s` | `0.100` | Command staleness window. |
| `max_consecutive_crc_errors` | `3` | After this many consecutive CRC failures, Enable is withdrawn. |
| `max_consecutive_violations` | `0` | `0` disables the guard. |
| `max_consecutive_rejects` | `0` | `0` disables the guard (rejections remain visible in diagnostics). |
| `max_consecutive_overruns` | `0` | `0` disables the policy (overruns counted only). |
| `soft_min_deg` / `soft_max_deg` | built-in KR210 | Must be set explicitly in `production_mode` and match PLC limits. |
| `plc_ip` | `192.168.99.56` | |
| `plc_rack` / `plc_slot` | `0` / `1` | |
| `db_proposal` / `db_feedback` | `100` / `101` | |
| `connect_timeout_ms` / `recv_timeout_ms` / `send_timeout_ms` | `300` / `40` / `40` | |
| `reconnect_min_ms` / `reconnect_max_ms` | `100` / `2000` | Exponential backoff bounds. |
| `connect_timeout_s` | `3.0` | Startup connect budget for `on_activate`. |

### 6.2 `RobotCartesianRtController` (ROS 2 parameters)

| Parameter | Default | Notes |
|:----------|:--------|:------|
| `joints` | `joint_a1 … joint_a6` | Must match the hardware interface joint names. |
| `tool_offset_x_m` | `0.195` | TCP offset along flange X (folded into OPW `c4`). |
| `max_velocity_rad_s` | `[1.2, 1.1, 1.1, 1.8, 1.8, 2.2]` | Ruckig limit. |
| `max_acceleration_rad_s2` | `[2.5, 2.2, 2.2, 3.5, 3.5, 4.5]` | Ruckig limit. |
| `max_jerk_rad_s3` | `[12, 10, 10, 18, 18, 22]` | Ruckig limit. |
| `joint_min_deg` | `[-185, -155, -120, -350, -125, -350]` | Must match supervisor soft limits and PLC limits. |
| `joint_max_deg` | `[185, 35, 160, 350, 125, 350]` | Same as above. |
| `expected_frame_id` | `"base_link"` | Empty disables the frame check. |
| `max_target_age_s` | `1.0` | `≤ 0` disables; zero-stamp messages are never rejected for age. |

> ⚠️ **Important:** `joint_min_deg` / `joint_max_deg`, the supervisor's `soft_min_deg` / `soft_max_deg`, and the PLC's `SoftLimMin` / `SoftLimMax` **must be identical**. A mismatch causes targets to be planned here and then rejected downstream, resulting in a hold.

---

## 7. Diagnostics & Observability

`RobotSupervisorSystem` exports the following **read-only** safety & diagnostic state interfaces (published on `/dynamic_joint_states`):

| Interface | Meaning |
|:----------|:--------|
| `safety/comm_ok` | Link healthy (RT alive ∧ snapshot valid ∧ heartbeat fresh ∧ optional session echo). |
| `safety/plc_state` | Current PLC state (`-1` when unknown / link down). |
| `safety/plc_axis_enable` | PLC reports axes enabled. |
| `safety/plc_estop` | PLC reports E-Stop active (forced `1.0` on link loss). |
| `safety/data_age_s` | Age of the last valid feedback snapshot (large on link loss). |
| `safety/io_errors` | Cumulative Snap7 I/O errors. |
| `safety/crc_errors` | Cumulative CRC32 failures. |
| `safety/stale_cmds` | Stale command drops. |
| `safety/hb_timeouts` | Heartbeat timeouts. |
| `safety/overruns` | RT deadline misses. |
| `safety/max_cycle_us` | Worst observed RT cycle time (µs). |
| `safety/rt_setup_failures` | Bitmask: `1=SCHED_FIFO`, `2=affinity`, `4=mlockall`. |
| `safety/rt_alive` | RT pulse: `1.0` if the RT thread is still ticking. |
| `safety/violation_trips` | Count of velocity/tracking violation trips. |
| `safety/io_overruns` | I/O thread deadline misses. |

The background `diag_loop()` additionally logs PLC state transitions, guard trips, and timing warnings at ≤ 2 Hz.

---

## 8. Build & Run

### Prerequisites
- ROS 2 (Humble or newer) with `ros2_control`, `controller_interface`, `hardware_interface`, `pluginlib`, `realtime_tools`
- `snap7` (Snap7 C library)
- `ruckig` (online trajectory generation)
- Eigen3
- PLC: Siemens **PLCSIM Advanced V6.0** (or a real S7-1500) running `FB_RobotSupervisor` in `OB30`
- Plant: **NVIDIA Isaac Sim** with `omni.physics.tensors`
- For production: a **PREEMPT_RT** kernel (`/sys/kernel/realtime`)

### Build
```bash
cd ~/ros2_ws
colcon build --packages-select robot_supervised_control \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

### Launch (simulation)
```bash
# Terminal 1 — Isaac Sim plant bridge (run from the package root)
python3 isaac_plant_bridge_full.py

# Terminal 2 — ros2_control + controller manager
ros2 launch robot_supervised_control test_supervisor.launch.py

# Terminal 3 — activate controller & send a target
ros2 control load_controller --set-state active cartesian_controller
ros2 topic pub /cartesian_controller/target_pose \
  geometry_msgs/PoseStamped '{header: {frame_id: base_link}, pose: {...}}'
```

### Launch (HIL / production)
The repository currently ships a single launch file,
`launch/test_supervisor.launch.py`. A dedicated production launch file
(configuring `production_mode:=true`, `require_rt:=true`, and the hardware
PLC IP/rack/slot) is a known TODO. Until then, HIL runs use the same launch
file with the appropriate `config/robot_6dof_hw.xacro` hardware parameters.

---

## 9. Testing

Tests are split across **six files**: five GTest suites (C++), one `pytest`
suite (Python / Isaac Sim contract).

### A. Automated Unit & Safety-Contract Tests

| Suite | Runner | Coverage |
|:------|:-------|:---------|
| `test_supervisor_protocol.cpp` | `colcon test` (GTest) | Protocol v2 Big-Endian round-trip (`DB100` / `DB101`) and single-bit-flip CRC32 detection. |
| `test_rt_executor.cpp` | `colcon test` (GTest, `MockTransport`) | CRC / `NaN` / session-isolation / frozen-heartbeat / stale-command / R-04 E-Stop pass-through / fail-closed step / session-echo / timeout-validation fail-safe paths. |
| `test_robot_supervisor_system.cpp` | `colcon test` (GTest) | `write()` state machine, latched `ReqState`, R-12 falling-edge interlock, degraded-link behavior. |
| `test_robot_kinematics.cpp` | `colcon test` (GTest) | FK/IK round-trip, closest-solution selection, joint-limit filtering. |
| `test_cartesian_controller.cpp` | `colcon test` (GTest) | Safety gate, IK rejection, Ruckig step output, hold/discard on comm loss. |
| `test_isaac_plant.py` | `pytest` | R-07 monotonic watchdog, R-08 corrupt-frame timestamp isolation, R-25 blocking states, per-tick step clamp, R-09 smooth recovery, `DB39` physics-alive gating. |

Run:
```bash
colcon test --packages-select robot_supervised_control
colcon test-result --verbose
pytest test/test_isaac_plant.py -v
```

The exact number of executed cases and pass/fail status is reported by
`colcon test-result --verbose` after the run.

### B. Hardware-in-the-Loop Fault-Injection Matrix (4 / 4)

| Test | Injected Fault | Expected Behavior | Result |
|:-----|:---------------|:------------------|:------:|
| **T1** Soft-limit & recovery | Command `joint_a2 > 15°`, then `-17.2°` | Rejects outward (`16#0002`), accepts inward recovery | **PASS** |
| **T2** Latched E-Stop | `safety/estop = 1.0` then `0.0` | Latched in `ReqState` & PLC `ESTOP (7)` until reset | **PASS** |
| **T3** ROS 2 freeze | `pkill -STOP -f ros2_control_node` | `seq` timeout → latched `LOST (8)`; arm halts within 100–200 ms | **PASS** |
| **T4** Transient glitch | PLC stop/restart mid-trajectory | Latched `LOST (8)`; `io_loop` reconnects with new `session_id`; arm stays locked | **PASS** |

▶️ [HIL fault-injection runs — see the Demo video](https://youtu.be/ttbR9EkX9FE)

---

---

## 10. End-to-End Cycle & Real-Time Timing Benchmark (Glass Pick-Place-Return)

To evaluate full-stack deterministic performance under a realistic industrial material-handling workflow, a complete **Glass Plate Pick-Place-Return cycle** (`benchmark_cycle.py`) was executed across `RobotCartesianRtController` + `RobotSupervisorSystem` (C++), **CODESYS PLC** (10 ms cyclic task over Modbus TCP port `5020`), and **Isaac Sim 5.1** (gravity enabled, 12-cup geometric vacuum gripper).

### A. Test Environment & Hardware

| Component | Specification |
|:----------|:--------------|
| **Host OS & Runtime** | Native Ubuntu 24.04 + Docker Engine (ROS 2 Jazzy, `ROS_DOMAIN_ID=42`) |
| **CPU** | Intel Core i7-14650HX (24 threads) |
| **GPU** | NVIDIA GeForce RTX 5060 Laptop GPU (8 GB VRAM, 55 W TGP) |
| **Simulator** | Isaac Sim 5.1 (`RaytracedLighting`, DLSS Ultra Performance, `TimeStepsPerSecond=50`, ~51 FPS active) |
| **PLC Controller** | CODESYS SoftPLC (`Supervisor_Task_10ms`, Modbus TCP big-endian, IEEE 802.3 CRC-32) |

### B. Stage-by-Stage Execution Breakdown
The trajectory streamer generates a Catmull-Rom + Quintic spline with closed-loop waypoint completion verification (`error ≤ 12 mm` and `max_vel < 0.025 rad/s` prior to state transition):

| Stage | Operation Type | Path Distance (m) | Duration (s) | Avg Speed (m/s) | Final TCP Error (mm) |
|:------|:---------------|------------------:|-------------:|----------------:|---------------------:|
| **Approach Line** | Cartesian Trajectory | 1.217 | 5.432 | 0.224 | 0.82 |
| **Suction ON + Grip Settle** | Vacuum Actuation & Dwell | — | 0.500 | — | — |
| **Pick Plate** | Descent to Glass Plate | 0.135 | 1.185 | 0.114 | 7.10 |
| **Lift Plate** | Vertical Extraction | 0.134 | 0.924 | 0.145 | 7.44 |
| **Transfer to StackL** | Multi-Waypoint Transport | 4.331 | 9.813 | 0.441 | 3.93 |
| **Suction OFF** | Payload Release | — | 0.400 | — | — |
| **Return to Line** | Return to Conveyor Home | 3.776 | 9.729 | 0.388 | 3.54 |
| **Total Cycle** | **Complete Pick-Place-Return** | **9.593** | **27.983** | **0.343** | **≤ 7.44** |

- **Motion-only duration:** `27.083 s` across `9.593 m` total TCP travel.
- **Total cycle time (including vacuum actuation & dwell):** `27.983 s` (**~128.6 plates/hour** sustained throughput).
- **Terminal positioning accuracy:** All stages settled within **`0.82 mm – 7.44 mm`** without overshoot or payload slip.

### C. Real-Time Latency & Jitter Percentiles (`P50` / `P90` / `P95` / `P99`)
Timing telemetry was sampled simultaneously across the ROS 2 trajectory streamer, the C++ real-time supervisor (`RtExecutor`), the CODESYS Modbus link, and the Isaac Sim PhysX step callback (`n = 600` physics steps):

| Subsystem Metric | Mean | P50 (Median) | P90 | P95 | P99 | Max | Target / Budget |
|:-----------------|-----:|-------------:|----:|----:|----:|----:|----------------:|
| **ROS 2 Control Stream Period (`control_period_ms`)** | 20.13 ms | **20.05 ms** | 20.38 ms | 20.41 ms | 20.55 ms | 22.03 ms | 20.00 ms (50 Hz) |
| **PLC Feedback Data Age (`plc_data_age_ms`)** | 7.66 ms | **4.33 ms** | 12.67 ms | 12.68 ms | 12.71 ms | 12.91 ms | < 200.0 ms watchdog |
| **C++ RT Supervisor Cycle (`rt_cycle_us`)** | 59.55 µs | **62.00 µs** | 62.00 µs | 62.00 µs | 62.00 µs | 62.00 µs | < 20,000 µs (0.31% load) |
| **Isaac Sim Physics Bridge Step (`step_ms`)** | 0.171 ms | **0.157 ms** | 0.213 ms | 0.228 ms | 0.292 ms | 1.852 ms | < 16.67 ms (60 FPS budget) |

- **Deterministic 50 Hz loop:** Median control period of **20.05 ms** with `P99` jitter of **+0.55 ms** (`20.55 ms`), keeping worst-case latency (`22.03 ms`) nearly 10× below the `200 ms` communication-loss watchdog.
- **Negligible RT supervisor overhead:** `RtExecutor` completed CRC-32 validation, safety checks, and step clamping in **62.0 µs (`P50`–`Max`)** (**0.31%** of the 20 ms cycle budget) with zero overruns.
- **Zero faults under full load:** Across the entire `9.593 m` trajectory, `crc_errors = 0`, `hb_timeouts = 0`, `violation_trips = 0`, and `io_overruns = 0`.

---

## 11. Functional Safety Boundary

This project is **not a certified safety function**. It is intended as a **research / digital-twin / HIL platform**. Any physical deployment **must** include:

- Independent **dual-channel hardware E-Stop** circuits.
- **Physical limit switches** and the vendor's **SafeOperation** module.
- **`PREEMPT_RT` kernel** isolation with verified CPU affinity and `mlockall`.
- Independent **safety PLC** review per **IEC 61508** / **ISO 13849-1**.
- FMEA / FMEDA and validation against the actual end-effector, payload, and workspace.

See `docs/FAILURE_MODE_ANALYSIS.md` for the full boundary specification.

---

## 12. Known Engineering Notes

- **Ruckig fixed period:** `RobotCartesianRtController` constructs Ruckig with a fixed `kDt = 0.020 s`. The `controller_manager` update rate **must** be 50 Hz for planned timing to match real time; this is not enforced at runtime.
- **IK limit filtering:** `RobotKinematics::inverseClosest()` filters with its **built-in** joint limits; the configured `joint_min_deg` / `joint_max_deg` are enforced by the `within_limits()` re-check in `update()`. Keep both in sync.
- **Eigen `auto` pitfall:** `const auto tcp = kinematics_->forward(q_now).translation();` stores a block referencing a destroyed temporary. Functionally benign on most toolchains; prefer `const Eigen::Vector3d tcp = ...`.
- **`get_optional().value_or(0.0)`:** an unreadable state interface is treated as `0.0`. With a healthy hardware interface the optional is always populated; treat this as a defensive fallback only.
- **`send_wcs_goal.cpp`:** helper node that publishes a `geometry_msgs/PoseStamped` on `~/target_pose`; useful for manual testing and scripting. It is not part of the safety path.
- **`mock_plc_transport.hpp`:** currently duplicated under both `include/robot_supervised_control/` and `test/`. Consolidate into `include/` to prevent ODR drift.

---

## 13. License & Credits

- Online trajectory generation: [Ruckig](https://github.com/pantor/ruckig).
- PLC communication: [Snap7](http://snap7.sourceforge.net/).
- Analytic IK: [`opw_kinematics`](https://github.com/Jmeyer1292/opw_kinematics) (vendored under `include/opw_kinematics/`).
- Physics: [NVIDIA Isaac Sim](https://developer.nvidia.com/isaac-sim).
- Framework: [ROS 2](https://docs.ros.org/) + [ros2_control](https://control.ros.org/).
