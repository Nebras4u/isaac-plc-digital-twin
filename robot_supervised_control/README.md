# Isaac Digital Twin — Vendor-Neutral Platform

[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.23312010.svg)](https://zenodo.org/badge/DOI/10.5281/zenodo.23312010)
[![License](https://img.shields.io/badge/License-Apache%202.0-blue.svg)](LICENSE)
[![Status](https://img.shields.io/badge/Status-Active-brightgreen)](CHANGELOG.md)
[![Tests](https://img.shields.io/badge/Tests-90%20pytest%20%2B%209%20standalone-success)](#testing)
[![ORCID](https://img.shields.io/badge/ORCID-0009--0001--2333--1502-a6ce39?logo=orcid&logoColor=white)](https://orcid.org/0009-0001-2333-1502)

A **vendor-neutral Digital Twin platform** for industrial robot arms.
The platform synchronizes any robot arm with any PLC through **ROS 2**,
using a transport-agnostic bridge and a robot-agnostic YAML configuration.

This folder (`vendor-neutral/`) is the evolution of two robot-specific
implementations — KUKA KR210 ([`../kuka/`](../kuka/)) and Yaskawa GP110
([`../yaskawa/`](../yaskawa/)) — into a reusable, configuration-driven
platform.

![S7-1500T ↔ ROS2 ↔ Isaac Sim Architecture and latency budget](https://raw.githubusercontent.com/Nebras4u/isaac-plc-digital-twin/main/vendor-neutral/docs/architecture_and_latency_budget.png)

## Safety Notice

> **This project is a simulation / digital-twin research platform. It is
> NOT a certified safety function and must not be used to protect people
> or physical machinery.**

- The e-stop, heartbeat, and watchdog logic (bridge, trajectory twin, PLC
  counters) is **functional monitoring** that stops the *simulated* robot.
  It is not designed, validated, or certified according to IEC 61508,
  ISO 13849-1, or IEC 62061.
- `tcp_json`, OPC UA, **ADS (Beckhoff)**, **Snap7 (Siemens S7)** and
  ROS 2 links carry no safety-rated integrity (no black channel, no
  safety protocol).
- A real installation needs an independent certified safety layer (for
  example an F-CPU with PROFIsafe and hardware E-Stop circuits).

## Table of Contents

- [Safety Notice](#safety-notice)
- [Environment](#environment)
- [Motivation](#motivation)
- [Companion Package: `robot_supervised_control` (C++)](#companion-package-robot_supervised_control-c)
- [What "Vendor-Neutral" Means](#what-vendor-neutral-means)
- [Architecture](#architecture)
- [Repository Structure](#repository-structure)
- [Supported Combinations](#supported-combinations)
- [Protocol Comparison (Measured — v4.0, Docker/VM)](#protocol-comparison-measured--v40-dockervm)
- [Quick Start](#quick-start)
- [Configuration](#configuration)
- [Testing](#testing)
- [Results](#results)
  - [End-to-End Cycle & Real-Time Timing Benchmark](#end-to-end-cycle--real-time-timing-benchmark-c-supervisor--codesys--isaac-sim-51)
- [Performance Tuning](#performance-tuning)
- [Documentation](#documentation)
- [Lineage](#lineage)
- [Known Limitations](#known-limitations)
- [Roadmap](#roadmap)
- [License](#license)
- [Contact](#contact)

## Environment

> **The performance numbers in this README depend on the environment.**
> Always re-measure on your own hardware before drawing conclusions.

The reference numbers (5.2 ms mean, 16.3 ms max) were measured on the
**author's reference machine**:

| Factor     | Reference machine                          |
| :--------- | :----------------------------------------- |
| OS         | Native Ubuntu 24.04                        |
| CPU        | Dedicated cores (no throttling)            |
| GPU        | NVIDIA, no passthrough                     |
| PLC server | Native Windows, low-latency                |
| Isaac Sim  | Native, 60 FPS stable, **gravity ENABLED** |
| ROS 2      | Jazzy                                      |
| RMW        | FastDDS                                    |
| `tcp_json` | msgpack + `TCP_NODELAY` + batch            |

> **Note on v3.1.3, v3.7, v4.0, and the protocol comparison:** The
> reference numbers above were measured on the reference machine with
> batch enabled at **60 Hz** (v3.1.2 and earlier). v3.1.3 fixed batch
> mode on the Windows server (`_TYPE_NAMES` mapping) and raised
> `poll_hz` to 120; v3.5–v3.7 added probe observability and trajectory
> fixes; v4.0 added the industrial type-safety layer; v4.1 added ADS;
> v4.2 added Snap7. **None of those versions have been re-measured on
> the reference machine.** All v3.1.3+ numbers, and the four-transport
> comparison, come from the **Docker/VM** environment described in
> [Protocol Comparison](#protocol-comparison-measured--v40-dockervm).

The **same code** on a **Docker / VM environment** (RTX 5060, shared
vCPUs, PLCSIM Advanced) gives different numbers — see the historical
sections and [Protocol Comparison](#protocol-comparison-measured--v40-dockervm).
This is expected and does not indicate a regression.

> **ADS + Docker note:** The Beckhoff TwinCAT 3 (ADS) driver has been
> verified inside the `isaac_reference_v3` container using
> `--network host`. All 4 ADS connection tests pass in 0.04 s. See
> [`docs/beckhoff_ads_setup.md`](docs/beckhoff_ads_setup.md).

**How to measure on your machine:**

1. Set `latency_probe: true` in `config/plc_ros_bridge.yaml`.
2. Run the bridge for ≥ 30 s.
3. Analyze `latency_probe.csv` with `ros2/analyze_probe.py`, or use
   the inline snippet in
   [Results (this machine — detailed, v3.1.2)](#results-this-machine--detailed-v312).

## Motivation

Previous generations were tightly coupled to a specific robot and a
specific PLC transport. Every migration required rewriting multiple files.

This folder removes those constraints:

> **Switch robots and PLCs by editing YAML — not by editing Python.**

Three abstractions make this possible:

1. **Transport abstraction** — `plc_drivers.py` provides a common
   `PlcDriver` interface with five implementations: `tcp_json`, `opcua`,
   `plc_api`, **`ads`** (Beckhoff TwinCAT 3), and **`snap7`** (Siemens
   S7-1500 over S7comm).
2. **Signal abstraction** — `plc_config.py` handles address mapping and
   value extraction, decoupled from any specific PLC protocol.
3. **Robot abstraction** — a single `robot.yaml` describes joints,
   limits, drives, and Isaac paths for any robot.

The main nodes (`trajectory_twin.py`, `plc_ros_bridge.py`,
`physics_twin.py`) stay focused on their responsibility and delegate
these concerns to the modules above.

**Since Gen 3.1**, configuration validation is **declarative**
(Pydantic v2 schema in `bridge_config.py`), with **versioning**,
**audit trail**, and a pytest suite covering the main structural rules.
A bad config fails **before** the bridge touches the PLC.

**Since Gen 4.0 (v4.0.0)**, the platform enforces **industrial type
safety**: per-signal `min`/`max` range, `strict_types` validator mode,
wire-level type checks in every driver, a boot-time type handshake,
per-signal rejection counters, and NaN/Inf rejection across all four
nodes. This closes the "silent coercion" class of bugs
(`int(3.9) → 3`, `float("nan")` passing through, `int → bool`, etc.)
at the cost of **+0.01 ms p99** on the one stage that actually
validates (`convert_pub`).

**Since Gen 4.2 (v4.2.0)**, the platform supports **five transports**
with a single `driver:` line, and publishes a **four-transport
full-loop comparison** (`cycle_ns`) so the choice between Snap7,
TCP-JSON, OPC UA, and ADS is data-driven.

## Companion Package: `robot_supervised_control` (C++)

The Python platform in this folder is the **reference implementation**.
Alongside it, the same vendor-neutral concept is implemented as a
production-grade **C++ `ros2_control` supervisor** under
[`../robot_supervised_control/`](../robot_supervised_control/) (v4.1).

| Feature | `vendor-neutral/` (Python) | `robot_supervised_control/` (C++) |
| :--- | :--- | :--- |
| Role | Reference platform, rapid iteration | Industrial supervisor, deterministic 50 Hz |
| ROS interface | `rclpy` nodes | `ros2_control` `SystemInterface` + `ControllerInterface` |
| PLC protocol | Per-transport drivers | Protocol v2 over **Modbus TCP (Port 5020)** & S7 (72 B proposal / 192 B feedback, Big-Endian, CRC32) |
| Real-time | `SingleThreadedExecutor` + I/O thread | `SCHED_FIFO` RT thread + lock-free triple buffers + `mlockall` |
| Safety | Watchdog + E-stop latch + NaN/Inf guards | Defense in depth: latched `ReqState` machine, falling-edge enable interlock (R-12), degraded-link E-stop pass-through (R-04), fail-closed step guard, multi-condition streak latching (CRC / violation / reject / overrun), `safety/rt_alive` pulse |
| Cartesian motion | (none) | `RobotCartesianRtController` (analytical IK + Ruckig) |
| Validated capabilities | Schema v2.3, four-transport comparison | Soft-limit rejection + inward-recovery test, 26 automated + 4 HIL fault-injection tests |

Both share the same philosophy (ROS 2 proposes, the PLC decides), the
same transport options (ADS, OPC UA, TCP-JSON, Snap7, PLCSIM direct),
and the same KUKA-in-Isaac-Sim digital twin. The Python platform is
where new transports and configs are validated; the C++ package is
where they are hardened.

## What "Vendor-Neutral" Means

| Axis         | Before                          | Now                                                          |
| :----------- | :------------------------------ | :----------------------------------------------------------- |
| PLC vendor   | Siemens only                    | Siemens S7, Beckhoff TwinCAT, any OPC UA server, TCP/JSON front-end |
| Robot vendor | KUKA only, then Yaskawa only    | Any articulated robot described in `robot.yaml`              |
| Transport    | TCP/JSON only, then OPC UA only | Selected by one YAML line (`tcp_json`, `opcua`, `plc_api`, `ads`, `snap7`) |

The same code runs unchanged across all combinations. Only configuration
differs.

## Architecture

```text
+----------------------------------------------------------------------+
|                          PLC (any vendor)                            |
|   Siemens S7-1500 - Beckhoff TwinCAT - Rockwell - OPC UA servers     |
+--------------------------------+-------------------------------------+
                                 |
                  one of five transports (YAML)
                                 |
      +--------------+-----------+-----------+--------------+--------------+
      |              |                       |              |              |
  tcp_json        opcua                  plc_api          ads           snap7
(Windows server) (native OPC UA)    (PLCSIM direct)  (TwinCAT 3)    (S7comm)
      |              |                       |              |              |
      +--------------+-----------+-----------+--------------+--------------+
                                 |
                    +------------v------------+
                    |  linux/plc_ros_bridge.py|
                    |  (+ bridge_config.py)   |   <-- Pydantic v2 (schema v2.3)
                    |  (+ plc_drivers.py)     |       + audit trail
                    |  (+ plc_config.py)      |       + type handshake (v4.0)
                    +------------+------------+
                                 |
                            ROS 2 topics
                                 |
                    +------------v------------+
                    |linux/trajectory_twin.py |
                    | (Ruckig + state machine)|
                    | + NaN/Inf guards (v4.0) |
                    +------------+------------+
                                 |
                    +------------v------------+
                    |  isaac/physics_twin.py  |
                    |  (inside Isaac Sim)     |
                    | + NaN/Inf guards (v4.0) |
                    +-------------------------+
```

### Runtime threading model

Since v3.1.2, `plc_ros_bridge.py` separates PLC I/O from ROS
callbacks:

- `tick()` (PLC read/write) runs in `_io_loop` on a **dedicated thread**.
- `on_joint_states()` (ROS subscriber) runs on a
  `SingleThreadedExecutor` and is delivered immediately, without
  waiting for a PLC read to finish.
- `_last_tick_end_ns` is recorded at the end of each `tick()` so the
  probe can measure the real `queue_delay`.

**Why it changed:** up to v3.1.1, `tick()` and `on_joint_states()` shared
the same `SingleThreadedExecutor`. That serialized the two callbacks and
avoided the GIL races that had caused 200–1000 ms read stalls on VMs,
but a slow PLC read (6–7 ms) delayed `/joint_states` delivery and
inflated `ros_back` to ~4.7 ms. Moving the I/O out of the executor
reduced `ros_back` by 92% (see
[Results (this machine — detailed, v3.1.2)](#results-this-machine--detailed-v312)).

**What to watch:** the two threads now share the GIL again, so keep an
eye on `avg_slow_gap_ms` in the `tick_stats` line (see
[Terminal output](#terminal-output)). A non-zero value means bridge-side
GIL contention.

`trajectory_twin.py` also uses a `SingleThreadedExecutor` (since
v3.1.2). `physics_twin.py` calls `rclpy.spin_once()` at the start of
each frame, before `step()` and `publish_states()`, so a setpoint that
arrived since the last frame is applied in the same frame.

Since v4.0, all four nodes reject non-finite values at their
boundaries. A NaN in `/joint_states` no longer silently freezes a
joint (its deadband comparison would return `False` forever); it
triggers `joint_angles_non_finite` and skips the `act_ang` write for
that tick.

## Repository Structure

```text
vendor-neutral/
|
+-- README.md                         # This file
+-- CHANGELOG.md                      # Gen 4 history
+-- requirements-dev.txt              # Pydantic + pytest
+-- pytest.ini                        # Test configuration
|
+-- windows/
|   +-- plc_server_win.py             # PLCSIM Advanced -> TCP/JSON (v4.0: batch + types + NaN guard)
|   +-- Run.txt                       # Quick-start usage notes
|
+-- linux/
|   +-- trajectory_twin.py            # Ruckig trajectory + state machine (v4.0: NaN/Inf guards)
|   +-- plc_ros_bridge.py             # ROS 2 <-> PLC bridge (v4.0: validator-mode _get, type handshake, counters)
|   +-- bridge_config.py              # Pydantic v2 schema v2.3 + migration + audit (Snap7 fields added)
|   +-- plc_drivers.py                # 5 transports (tcp_json/opcua/plc_api/ads/snap7) with _wire_type_check
|   +-- plc_config.py                 # signal mapping + extractor
|   +-- bridge_logger.py              # Structured logging
|
+-- ros2/
|   +-- analyze_probe.py              # Offline CSV analysis
|   +-- test_probe_chain.py           # 9 standalone probe tests (v4.0)
|
+-- tests/
|   +-- conftest.py
|   +-- test_bridge_config.py         # 33 tests: schema v2.3 + migration + safety
|   +-- test_physics_twin.py          # 4 tests: JointMapper
|   +-- test_trajectory_twin.py       # 27 tests: Ruckig + NaN guards
|   +-- test_industrial_patch.py      # 12 tests: act_ang policy, estop lock, deadline, physics latch
|   +-- test_beckhoff_ads_connection.py # 4 tests: ADS connection/read/write (Docker, --network host)
|
+-- isaac/
|   +-- physics_twin.py               # Articulation driver (v4.0: NaN/Inf guards)
|   +-- Main_Robot_L_URDF_tool.urdf
|   +-- Full_Control.usd
|
+-- config/
|   +-- plc_ros_bridge.yaml           # Signal mapping (schema_version: 2.3, driver: opcua|tcp_json|plc_api|ads|snap7)
|   +-- robot.yaml                    # Joints, limits, Ruckig, drives, warn_cooldown
|
+-- tools/
|   +-- latency_simpel.py             # Quick latency check
|   +-- latency_academic.py           # LBP / p99.9 / jitter
|   +-- latency_full_loop.py          # Full-loop L1+L2+L3+L4
|   +-- compare_results.py            # A/B comparison tool
|   +-- srv.py                        # Clock responder
|   +-- cli.py                        # Clock drift client
|   +-- info.txt
|
+-- plc/
|   +-- SCL_heartbeat_OB30.txt
|   +-- SCL_MAIN.txt
|   +-- SCL_heartbeat_OB30-init.txt
|   +-- SCL_MAIN-init.txt
|   +-- DB.txt
|
+-- docs/
    +-- migration.md
    +-- beckhoff_ads_setup.md         # TwinCAT 3 (ADS) setup & troubleshooting
    +-- latency_comparison.md         # Full comparison report (incl. four-transport cycle_ns)
    +-- latency_full_loop_OPC-UA.md   # Baseline report
    +-- upgrade_report.html           # Session report: Prototype -> Production Grade
```

## Supported Combinations

| PLC | Transport | Robot | Mean Latency (`cycle_ns`, Docker/VM) | Status |
| :-- | :-- | :-- | :-- | :-- |
| Siemens S7-1500 (PLCSIM Adv.) | `plc_api` | KUKA KR210 | TBD | Verified |
| Siemens S7-1500 (PLCSIM Adv.) | `tcp_json` | KUKA KR210 | 23.28 ms | Verified |
| Siemens S7-1500 (PLCSIM Adv.) | `snap7` | Any robot in `robot.yaml` | 23.11 ms | Verified |
| Beckhoff TwinCAT 3 (ADS) | `ads` | Any robot in `robot.yaml` | 40.21 ms | Verified (Docker) |
| Any OPC UA server | `opcua` | Any robot in `robot.yaml` | 36.54 ms | Verified |
| Siemens S7-1500 | `opcua` | Yaskawa GP110 | TBD | Structural |

> **Note:** The *Mean Latency* column here is the full-loop
> `cycle_ns` from the Docker/VM measurement described in
> [Protocol Comparison](#protocol-comparison-measured--v40-dockervm).
> It is **not** comparable to the reference-machine 5.2 ms mean from
> v3.1.2 (different metric, different environment).
>
> "Structural" = code path exercised, imports work; full end-to-end
> verification on that combination is pending.

## Protocol Comparison (Measured — v4.0, Docker/VM)

> **Different metric from [Control-Loop Latency (reference)](#control-loop-latency-reference).**
> The numbers below are the **full-loop cycle**
> (`cycle_ns = write_done_ns - t_rs`), i.e. PLC → ROS → Isaac → ROS → PLC,
> measured on the Docker/VM environment described in
> [Environment](#environment). The reference-machine numbers
> (5.2 ms mean, v3.1.2) are a different stage/metric and have **not**
> been re-measured with this `cycle_ns` definition.
> **Do not compare rows across the two sections.**

### Environment (this run)

| Item | Value |
| :-- | :-- |
| OS | Ubuntu 24.04 (Docker) |
| CPU | Shared vCPU (24 cores, `taskset`) |
| GPU | RTX 5060, 8 GB |
| PLC server | PLCSIM Advanced V6.0 |
| ROS 2 | Jazzy |
| RMW | FastDDS |

### Full-loop cycle — `cycle_ns` (ms)

| Transport | Rows | Mean | p50 | p95 | p99 | Max |
| :-- | --: | --: | --: | --: | --: | --: |
| Snap7 (S7) | ~1.5k | 23.11 | 19.58 | 37.74 | 39.35 | 53.64 |
| TCP-JSON | ~2.1k | 23.28 | 19.20 | 37.70 | 40.55 | 200.64 |
| OPC UA | ~3.0k | 36.54 | 38.04 | 41.87 | 42.87 | 178.78 |
| ADS (TwinCAT) | ~1.3k | 40.21 | 40.97 | 49.33 | 52.87 | 64.96 |

### LBP (Latency Bound Probability) — `cycle_ns` ≤ threshold

| Threshold | Snap7 | TCP-JSON | OPC UA | ADS |
| :-- | --: | --: | --: | --: |
| ≤ 20 ms | ~55% | ~57% | ~4% | ~15% |
| ≤ 30 ms | ~85% | ~83% | ~12% | ~6% |
| ≤ 40 ms | ~97% | ~95% | ~60% | ~42% |
| ≤ 50 ms | ~99.5% | ~99% | ~93% | ~93% |
| ≤ 60 ms | 100% | ~99.9% | ~97% | ~99.5% |
| ≤ 100 ms | 100% | ~99.95% | ~99.7% | 100% |

### Interpretation

**Snap7 and TCP-JSON** deliver the best full-loop cycle
(mean ≈ 23 ms, p50 ≈ 19 ms) on this environment. Both distributions
are **bimodal**: a fast cluster at ~19–22 ms and a slower cluster at
~35–40 ms, depending on whether `act_ang` was written in the same
tick — which is why Mean sits well above p50.

**OPC UA** has a higher p50 (38.04 ms) and a p99 of 42.87 ms, but also
catastrophic outliers up to 178.78 ms (likely reconnect or GC).
This is why its Mean (36.54 ms) lands *below* its p50: a right-skewed
distribution with a long tail.

**ADS** has the highest mean (40.21 ms) but the tightest
range (19.8–65.0 ms), and the lowest absolute Max among OPC UA and
ADS. The elevated baseline is expected from the extra hops through
the AMS router, but ADS is the most stable transport (no outlier
above 65 ms).

**Snap7 vs TCP-JSON:** statistically tied on this run. Snap7 has the
tighter tail (Max 53.64 ms vs 200.64 ms), making it the cleaner
choice when a hard upper bound on cycle time matters.

**Probe health:** `probe_rejected == 0` and
`probe_order_violations == 0` in all four runs, meaning the tag
chain was complete and well-ordered across every recorded sample.

## Quick Start

### Prerequisites

**Windows** (only if using `tcp_json`):

- Python 3.x with `pythonnet`
- PLCSIM Advanced V6.0
- `pip install msgpack`

**Linux** (bridge + trajectory twin):

- Ubuntu 22.04 / 24.04
- ROS 2 Humble or Jazzy
- Python 3.10+
- `pip install "pydantic>=2.0,<3" ruckig numpy pyyaml msgpack`
- For running the tests: `pip install pytest pytest-cov`
- For ADS: `pip install pyads`
- For Snap7: `pip install "python-snap7>=3.0"`

> **PEP 668 note:** on Python 3.11+ systems (Ubuntu 24.04+), install into
> a virtual environment, not the system Python:
>
> ```bash
> python3 -m venv --system-site-packages plc_env
> source plc_env/bin/activate
> pip install "pydantic>=2.0,<3" pytest pytest-cov ruckig
> ```

**Isaac Sim host:**

- Isaac Sim 5.1 (5.0 supported)
- ROS 2 Bridge extension enabled

### Startup Sequence

```bash
# 1. Windows: TCP/JSON server (only if driver: tcp_json)
cd windows && python plc_server_win.py --host 0.0.0.0 --port 5000

# 2. Isaac Sim Script Editor: physics twin
#    Run: isaac/physics_twin.py

# 3. Linux: PLC <-> ROS bridge (with CPU pinning for latency)
taskset -c 2 python3 linux/plc_ros_bridge.py \
    --ros-args -p config:=config/plc_ros_bridge.yaml

# 4. Linux: trajectory twin (Ruckig trajectory generator)
taskset -c 3 python3 linux/trajectory_twin.py \
    --ros-args -p robot:=config/robot.yaml

# 5. Docker: run the ADS test inside the container (requires --network host)
docker run --network host -it your_image_name bash -c \
    "cd /workspace && pytest tests/test_beckhoff_ads_connection.py -v"
```

### Switching Transport

Edit one line in `config/plc_ros_bridge.yaml`:

```yaml
plc:
  driver: opcua          # change to: tcp_json | opcua | plc_api | ads | snap7
```

Everything else stays the same.

### Validate Config Before Running

You can validate a config file without starting the bridge:

```bash
python3 -c "from bridge_config import load_bridge_config; \
            cfg, h = load_bridge_config('config/plc_ros_bridge.yaml'); \
            print(f'OK schema={cfg.schema_version} hash={h[:12]}...')"
```

On error, this prints a precise message with field path and location:

```text
ConfigError: config validation failed for config/plc_ros_bridge.yaml:
1 validation error for BridgeConfig
robot.cmd_ang[0]
  Value error, signal 'missing' referenced in 'robot.cmd_ang[0]'
  is not defined in 'signals' [type=value_error]
```

### Isaac Sim Setup (`physics_twin.py`)

`physics_twin.py` runs inside Isaac Sim's Script Editor and connects the
simulated robot to the ROS 2 graph. It is responsible for:

- Reading `robot.yaml` to find the robot prim paths and drive gains.
- Creating an `Articulation` object and initializing it.
- **Keeping gravity ENABLED** (real physics). Isaac Sim 5.1 does not
  expose a gravity-compensation API on `Articulation`, so compensation
  is achieved implicitly through the high drive stiffness configured in
  `robot.yaml`. The arm is **not** weightless — it holds position under
  real gravity because the drives are stiff enough to counteract it.
- Publishing `/joint_states` at 60 Hz (default; `DEFAULT_PUBLISH_HZ = 120.0`
  in v3.7+ for tighter latency).

**Gravity handling:** gravity is kept **enabled** throughout the
simulation. There is no `disableGravity=True` and no
`disable_gravity_for_robot_links()` call. Tracking accuracy measured
under full gravity load is reported in
[Tracking Accuracy](#tracking-accuracy) (~0.0254° max on `joint_2`).
This reflects real tracking performance, not a weightless simulation.

**Recovery from Stop/Play:** PhysX invalidates simulation views whenever
the timeline is stopped or the stage is modified. `physics_twin.py`
detects this via `_needs_reinit` and rebuilds the `Articulation`
automatically — no manual restart required.

**Startup order (important):**

1. Open Isaac Sim (do **not** press Play yet).
2. Run `physics_twin.py` in the Script Editor.
3. Wait for `PhysicsTwin ready. DOF=... gravity=ENABLED`.
4. Then press **Play**.

> **Known issue (Isaac Sim 5.1):** `Articulation.initialize()` may hang
> if Play has not been pressed at least once. If you see
> `Initializing articulation...` and nothing else for > 30 s, press Play
> and re-run `physics_twin.py`.

#### ROS 2 Bridge environment (Isaac Sim)

Isaac Sim 5.1 ships its **own Python 3.11** and its **own ROS 2 libraries**.
It does **not** use the system ROS 2 (Python 3.12). To make `rclpy`
available inside Isaac Sim, start Isaac Sim from a terminal with:

```bash
export ROS_DISTRO=jazzy
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:/isaac-sim/exts/isaacsim.ros2.bridge/jazzy/lib
/isaac-sim/kit/kit /isaac-sim/apps/isaacsim.exp.full.kit
```

**Do not** `source /opt/ros/jazzy/setup.bash` before starting Isaac Sim
— that points Isaac Sim to the system `rclpy` (Python 3.12), which is
ABI-incompatible with Isaac Sim's Python 3.11.

`plc_ros_bridge.py` and `trajectory_twin.py` run on the **system** ROS 2
(Python 3.12) and communicate with Isaac Sim through DDS.

## Configuration

### Schema v2.3 — Pydantic validation with per-signal type/range policy

`bridge_config.py` defines the config schema declaratively with Pydantic
v2. Version history:

| Schema | Introduced | Highlights |
| :-- | :-- | :-- |
| v1.0 | v3.0.0 | Hand-written validator |
| v2.1 | v3.1.0 | Pydantic v2, `extra="forbid"`, `Field(gt=, le=)`, sha256 audit trail, versioning |
| v2.2 | v4.0.0 | Per-signal `min`/`max`/`strict`/`reject_non_finite`/`allow_int_for_float`, `strict_types`, `strict_type_handshake`, `publish[].type` cross-check |
| v2.3 / v2.5 | v4.2.0 | `PlcConfig.rack`/`slot`, `SignalConfig.db_num`/`byte_offset`/`bit_offset`, `SignalConfig.s7_type` (`bool` / `int16` / `int32` / `lreal`), consistency checks between `s7_type` and generic `type` |

`CURRENT_SCHEMA_VERSION = "2.3"` in `bridge_config.py`. The added Snap7
fields are optional and only consulted when `driver: "snap7"` is active;
all v2.2 configs continue to load unchanged.

Benefits over the hand-written v1.0 validator:

| Aspect | Before (v1.0) | After (v2.3) |
| :-- | :-- | :-- |
| Validation code | ~60 lines, hand-written | Declarative Pydantic model |
| Unknown fields | Silently ignored | Rejected (`extra="forbid"`) |
| Numeric ranges | Not checked | `Field(gt=, le=)` + per-signal `min`/`max` |
| Error messages | `signal 'x' is used but not defined` | `signal 'x' referenced in 'robot.cmd_ang[0]' …` |
| Cross-reference | Manual, no context | Automatic, with field location |
| Direction sanity | Partial | Every `cmd_ang`/`act_ang`/`ack` checked |
| Address safety | None | Rejects `\x00`, `\n`, `\r`, `..` |
| Versioning | None | `schema_version` + migration chain (v1.0/v2.0/v2.1/v2.2 → v2.3) |
| Audit trail | None | sha256 hash + timestamp in JSONL |
| E-stop forwarding | None | Enforced at config load (opt-out for tests) |
| Signal type policy | None | `min`/`max`/`strict`/`reject_non_finite`/`allow_int_for_float` |
| Publish type check | None | `publish[].type` must equal `signals[].type` |
| Snap7 addressing | None | `db_num`/`byte_offset`/`bit_offset`/`s7_type` (v2.3) |
| Unit tests | 0 | 86 (plus 9 standalone probe tests) |

**Backward compatibility:** configs without `schema_version` are treated
as v1.0 and migrated to v2.3 in-memory. v2.0, v2.1, and v2.2 configs are
also migrated in-memory. No manual edits required.

**Fail-fast guarantee:** a bad config is rejected **before** the bridge
attempts to open a socket. There is no possibility of starting the bridge
with invalid signals, ranges, or cross-references.

### `config/plc_ros_bridge.yaml` — Signal mapping

```yaml
schema_version: "2.3"       # v1.0/v2.0/v2.1/v2.2 files migrate in-memory

latency_probe: true         # enable per-tick CSV timing probe

plc:
  driver: opcua               # opcua | tcp_json | plc_api | ads | snap7
  endpoint: opc.tcp://192.168.100.50:4840   # opcua only
  host: 192.168.100.18                      # tcp_json / ads / snap7
  port: 5000                                # tcp_json only
  timeout: 1.5                              # all drivers — see note below
  # --- ADS only ---
  ams_net_id: "192.168.122.215.1.1"
  local_ams_net_id: "192.168.122.1.1.1"
  ams_port: 851
  # --- Snap7 only ---
  rack: 0
  slot: 1

poll_hz: 200
watchdog_timeout: 4.0

strict_types: true              # v4.0: validator mode (industrial default)
strict_type_handshake: true     # v4.0: abort connect on type mismatch

logging:
  level: INFO
  console: true
  to_ros: false              # do NOT duplicate to ROS logger
  file: logs/bridge.log
  json_file: logs/bridge.jsonl
  max_bytes: 10485760
  backup_count: 5

vars:
  ns: 'ns=3;s="MAIN_KUKA_KR210_L150_L"'
  db: 'MAIN_KUKA_KR210_L150_L'

signals:
  cmd_ang:
    addr: 'MainRobotLeft_CmdAng'
    type: float
    dir: read
    min: -360.0
    max:  360.0

  act_ang:
    addr: 'MainRobotLeft_ActAng'
    type: float
    dir: write
    min: -360.0
    max:  360.0

  hb_counter:
    addr: 'Heartbeat_Counter'
    type: int
    dir: read
    min: 0
    max: 2147483647

  hb_ack:
    addr: 'ROS_Ack_Counter'
    type: int
    dir: write
    min: 0
    max: 2147483647

  cmd_ack:
    addr: 'MainRobotLeft_CmdAck'
    type: bool
    dir: write

  axis_enable:
    addr: 'MainRobotLeft_CmdEnable'
    type: bool
    dir: read

  estop:
    addr: 'MainRobotLeft_Emergency_Stop_Active'
    type: bool
    dir: read

  velocity_scale:
    addr: 'MainRobotLeft_Vlcty'
    type: float
    dir: read
    min: 0.0
    max: 1000.0

publish:
  - {topic: /plc/emergency_stop, signal: estop,          type: bool}
  - {topic: /plc/axis_enable,    signal: axis_enable,    type: bool}
  - {topic: /plc/velocity_scale, signal: velocity_scale, type: float}

heartbeat:
  counter: hb_counter
  ack: ros_ack_counter

robot:
  joints:  [joint_1, joint_2, joint_3, joint_4]
  cmd_ang: [cmd_ang]     # one array signal (all joints)
  act_ang: [act_ang]
  cmd_ack: cmd_ack
```

**Schema v2.3 rules enforced at startup:**

- `plc.driver` must be one of `tcp_json`, `opcua`, `plc_api`, `ads`, `snap7`.
- `tcp_json` and `snap7` require `plc.host`; `opcua` requires `plc.endpoint`;
  `ads` requires `plc.host`, `ams_net_id`, `local_ams_net_id`.
- `poll_hz ∈ (0, 1000]`; `watchdog_timeout ∈ (0.1, 60]`; `backoff_max ∈ (0, 600]`.
- `signals` must be non-empty.
- Every signal referenced in `robot`, `publish`, `heartbeat` must exist in
  `signals`.
- `robot.cmd_ang` signals must have `dir: read`; `act_ang` and `*_ack`
  must have `dir: write`.
- `publish[].signal` must have `dir: read`.
- `publish[].type` must equal `signals[].type`.
- `publish` must forward the PLC E-stop to `/plc/emergency_stop` unless
  `estop_forwarding_required: false` is set (test/simulation only).
- `addr` must not contain `\x00`, `\n`, `\r`, or `..`.
- `min`/`max` must be finite, `min < max`, and only on `int`/`float` signals.
- **Snap7:** every signal with `driver: snap7` requires `db_num` and
  `byte_offset`. `s7_type='bool'` requires `type='bool'`;
  `s7_type` in `('int16','int32')` requires `type='int'`;
  `s7_type='lreal'` requires `type='float'`.
- Unknown top-level or nested fields are rejected.

**Why `timeout: 1.5`?** The PLC server occasionally has a 200–1000 ms
cold-start stall (new TCP connection, first read after reconnect). A
timeout under ~200 ms fires the reconnect cascade on every such stall,
publishes a spurious e-stop, and requires a 1 s backoff. 1.5 s absorbs
all observed stalls in a single read attempt while still surfacing a
genuine link failure within two poll periods.

**Why `to_ros: false`?** When both the console/file handler and the ROS
logger are attached, every record appears twice on the terminal. The
JSONL file retains full structure; the ROS echo is redundant.

**Why `watchdog_timeout: 4.0`?** The bridge treats a gap of > 4 s
between successful ticks as a liveness failure and publishes
`/plc/emergency_stop`. At 200 Hz with 200–400 ms server stalls, 4 s is
the first threshold that does not produce false positives.

**Why `strict_types: true`?** In this mode, `_get` is a validator: it
rejects `str → int` (`int("5")`), `float → int` truncation
(`int(3.9) → 3`), `int → bool` (`2 → True`), NaN/Inf on float
signals, and out-of-range values. Rejections surface as
`signal_rejected` log entries and increment
`signal_rejections_total` on the `tick_stats` line. Set to `false` for
transitional deployment: `_coerce_legacy` restores v3.7 behaviour but
still applies `_to_int_checked` (no silent truncation) and
`_to_finite_float` (no silent NaN).

**Why `strict_type_handshake: true`?** On connect, the bridge sends
`{"cmd":"types"}` to `plc_server_win.py` v4.0 and compares the declared
types against the config. A mismatch logs `config_type_mismatch` and,
with the flag set, aborts the connection. Requires a v4.0 server;
against v3.3 the bridge logs `type_handshake_unavailable` and continues.

**Audit trail:** on startup, the bridge logs `config_loaded` with the
sha256 of the canonicalised config, the `schema_version`, and an
ISO-8601 UTC timestamp. This is appended to both the human log and the
JSONL file:

```json
{"event":"config_loaded","hash":"751ed1fb...729ed5","schema_version":"2.3",
 "timestamp_utc":"2026-11-01T11:57:02.810316+00:00",
 "path":"plc_ros_bridge.yaml","node":"plc_ros_bridge"}
```

The hash is deterministic — same content → same hash across runs,
across machines. Use it to verify that a config has not changed between
two deployments, or to match an experiment log to the exact config used.

> **Important:** `/plc/cmd_ang` is republished on **every tick**, even when
> the joint targets have not changed. `trajectory_twin.py` uses message
> recency as a liveness signal (0.5 s watchdog). Deduplicating unchanged
> `cmd_ang` messages causes the twin to stop publishing setpoints and the
> robot silently stops moving. Only the state topics
> (`/plc/velocity`, `/plc/axis_enable`, `/plc/emergency_stop`,
> `/plc/ros_alive`, `/plc/comm_state`) are deduped — they are latched
> state and rarely change.

**QoS (since v3.1.2):** the high-rate streams `/plc/cmd_ang`,
`/servo_setpoints`, and `/joint_states` use `BEST_EFFORT` with
`depth=1`. Old samples are dropped instead of queued. `RELIABLE`
publishers remain compatible with `BEST_EFFORT` subscribers, so no
migration is needed.

### `config/robot.yaml` — Robot description

> **Note:** The Isaac Sim URDF (`isaac/Main_Robot_L_URDF_tool.urdf`) is a
> **4-axis approximation** of a KUKA KR210 L150 (6-axis). Links L3+L4 and
> L5+L6 are merged, masses are scaled to a realistic total of 1410 kg,
> and `joint_4` origin matches the PLC tool length (`LF = 89.084 mm`).
> `joint_5` is present in the URDF (passive physics) but not in
> `controlled_joints` (not commanded by the PLC). The same code works on
> the original 6-axis URDF by editing `robot.yaml` only.

Used by `trajectory_twin.py` (and the Isaac physics twin): joints, limits
(`limits_deg`), Ruckig limits (`ruckig`), drive gains, and Isaac prim paths.
`all_joints` includes the passive joint (`joint_5`); `controlled_joints`
are the axes commanded by the PLC. Since v4.0, `warn_cooldown` also lives
here (throttles per-joint rejection warnings in `trajectory_twin.py` and
`physics_twin.py`).

**Validated at startup (since v2.1):**

- Every `controlled_joints` entry must have `limits_deg`.
- `limits_deg[joint]` must be `[lower, upper]` with `lower < upper`.
- `hi − lo ≤ 720°` (rejects unit-confusion: degrees vs radians).
- `ruckig.control_hz ∈ (0, 1000]`, `max_vel > 0`, `max_acc > 0`,
  `max_jerk > 0`, `jump_threshold_rad > 0`.

A malformed `robot.yaml` fails at startup, not mid-trajectory.

### Terminal output

`trajectory_twin.py` prints a column-aligned table once per second:

```text
joint           cmd_deg    actual_deg     setpt_deg
--------------------------------------------------
joint_1           33.000        33.004        33.002
joint_2          -60.000       -59.981       -59.987
joint_3           66.000        66.006        66.003
joint_4            0.000        -0.000        -0.000
```

`cmd_deg` comes from `/plc/cmd_ang`, `actual_deg` from `/joint_states`
(feedback from the Isaac physics twin), and `setpt_deg` is the Ruckig
output going to `/servo_setpoints`. All angles in degrees for readability;
the published `JointState` messages still use radians, per ROS convention.

`plc_ros_bridge.py` prints a `tick_stats` line every ~10 s:

```text
tick_stats | ticks=600 slow=1 slow_pct=0.17 avg_slow_sock_ms=324.13 avg_slow_gap_ms=0.0
```

- `slow_pct` should stay under 0.5% on a healthy host.
- `avg_slow_gap_ms > 0` indicates GIL contention (bridge-side).
- `avg_slow_sock_ms > 0` indicates real server-side stalls (not bridge-side).

**Probe stats (since v3.1.3, extended v3.7/v4.0):** if
`latency_probe: true`, the same `tick_stats` line also carries:

```text
probe_sent=1800 probe_attempted=136 probe_rows=136
probe_rejected=0 probe_order_violations=0 signal_rejections_total=0
```

- `probe_sent` — number of probe tags emitted by the bridge (`/plc/cmd_ang`)
- `probe_attempted` — total `record()` calls (all sources; `>= probe_sent`)
- `probe_rows` — number of CSV rows successfully written
- `probe_rejected` — malformed tags (should stay 0)
- `probe_order_violations` — timestamps not monotonic along the chain
  (should stay 0)
- `signal_rejections_total` (v4.0) — cumulative count of rejected signal
  values. On any rejection the line also carries
  `signal_rejections={...}` with the per-signal breakdown.

## Testing

### Running the test suite

```bash
# From the vendor-neutral folder
cd /path/to/vendor-neutral
python3 -m pytest test_bridge_config.py test_physics_twin.py \
                 test_probe_chain.py test_trajectory_twin.py \
                 test_industrial_patch.py -q
```

Expected output:

```text
============================== 86 passed in ~1.1s ==============================
```

Breakdown (approximate):

- `test_bridge_config.py` — 33 tests (schema v2.3: min/max, strict,
  publish type cross-check, estop rule, Snap7 db_num/s7_type rules)
- `test_physics_twin.py` — 4 tests (JointMapper)
- `test_probe_chain.py` — 9 tests (probe + `_bind_physics_v4_helpers`)
- `test_trajectory_twin.py` — 27 tests (Ruckig + non-finite rejection)
- `test_industrial_patch.py` — 12 tests (act_ang write policy, estop lock,
  io_loop deadline, physics estop latch)

To list the collected tests without running them:

```bash
python3 -m pytest test_*.py --collect-only -q
```

### Standalone probe tests (not pytest)

`test_probe_chain.py` runs standalone as well (its `__main__` block):

```bash
python3 test_probe_chain.py
# Expected: 9/9 passed
```

### What is tested

The 86 pytest tests cover the **main structural rules** enforced by
the schema, the Ruckig planner, and the industrial patch (`act_ang`
write policy, estop lock, deadline counting, physics estop latch).
Each test maps to a specific industrial risk.

#### `test_bridge_config.py` — 33 tests

Covers: minimal valid config, v1.0 migration, missing driver, unknown
field rejection, empty signals, `poll_hz` range, driver-specific
requirements (host/endpoint), cross-reference with location, direction
sanity, address safety (`\x00`/`\n`/`\r`/`..`), estop forwarding rule
(required/opt-out/present), the v2.2 additions
(`signal_min_max_accepted`, `signal_min_gt_max_rejected`,
`signal_min_on_non_numeric_rejected[bool|string]`,
`signal_min_non_finite_rejected`, `publish_type_must_match_signal`,
`strict_types_default_true`, `strict_type_handshake_opt_in`,
`signal_strict_override`, `reject_non_finite_default_true`,
`allow_int_for_float_default_true`), and the v2.3 Snap7 additions
(`snap7_signal_requires_db_and_byte`, `snap7_s7_type_requires_matching_type`).

#### `test_trajectory_twin.py` — 27 tests

Ruckig parameter validation (9 parametrized `rejects_bad_params`),
`test_ruckig_accepts_valid_params`, `test_ruckig_accepts_per_axis_arrays`,
`test_ruckig_rejects_wrong_array_length`, `test_brake_jerk_scaled`,
`test_set_target_rejects_non_finite`,
`test_sync_state_zeros_velocity_on_jump`,
`test_sync_state_refuses_non_finite_input`, `test_publish_*` (4),
`test_needs_target_update_on_new_cmd`, `test_same_cmd_does_not_reset_target`,
`test_stopping_to_idle_clears_last_applied`, `test_bad_command_starts_braking`,
`test_estop_starts_braking`, `test_cmd_timeout_starts_braking`,
`test_servo_tick_does_not_consume_tag`.

#### `test_physics_twin.py` — 4 tests

JointMapper identity / reordering / mismatch / roundtrip.

#### `test_industrial_patch.py` — 12 tests

`act_ang` write policy (`_act_ang_needs_write` / `_mark_written` /
`_write_failed`), estop lock (`_pub_locked` with a busy lock),
io_loop deadline counting (`_deadline_miss`, `_max_overrun_ms`),
physics estop latch (`_estop_hold_isaac`, latch-once, hold-after-clear,
refresh-failure, second-latch).

#### `test_beckhoff_ads_connection.py` — 4 tests (ADS)

Connection open, Boolean read, LREAL array read, LREAL array write.
Verified inside Docker (`--network host`) in 0.04 s.

#### `test_probe_chain.py` — 9 tests

Probe chain: clean row, dedupe, short tags, untagged `/joint_states`
does not erase tag, physics keeps tag across publishes, physics drops
after timeout, physics refuses non-finite, trajectory keeps 6-part tag,
trajectory refuses non-finite, `analyze_probe.py` smoke.

### Why unit tests matter here

The code is used to drive a real PLC and a real robot. A regression
introduced during a future refactor (e.g. removing the `Field(gt=0)`
constraint from `poll_hz`, or dropping a `math.isfinite` guard from a
hot path) would not be visible until the bridge is running under load —
at which point the failure mode is either a crash, a frozen host, or a
silently miscast signal written to the PLC. The tests make that
regression visible in ~1 s whenever they are run.

### Running tests in CI (optional)

Add to `.github/workflows/test.yml`:

```yaml
name: tests
on: [push, pull_request]
jobs:
  test:
    runs-on: ubuntu-24.04
    steps:
      - uses: actions/checkout@v4
      - uses: actions/setup-python@v5
        with:
          python-version: "3.12"
      - run: pip install "pydantic>=2.0,<3" PyYAML pytest pytest-cov ruckig numpy
      - run: pytest test_bridge_config.py test_physics_twin.py test_trajectory_twin.py -q --cov=bridge_config
```

## Results

### Tracking Accuracy

Measured on KUKA KR210 through `tcp_json`, **with gravity enabled** (real
physics; compensation achieved through high drive stiffness in
`robot.yaml`, not by disabling gravity):

| Joint | Setpoint | Actual | Error |
| :-- | --: | --: | --: |
| joint_1 | 30.0002° | 30.0002° | 0.0001° |
| joint_2 | -29.9603° | -29.9349° | 0.0254° |
| joint_3 | 60.0097° | 60.0133° | 0.0036° |
| joint_4 | -0.0025° | -0.0033° | 0.0008° |
| joint_5 | -0.4668° | -0.4668° | 0.0000° |

**Maximum error: 0.0254° on `joint_2` under full gravity load.**

> **Note:** `joint_5` is passive. Its setpoint is taken from the measured
> position, so its 0.0000° error is zero by construction and is not a
> tracking result.

### Soft-Limit Rejection & Recovery (HIL, C++ supervisor)

In the companion `robot_supervised_control` package, the PLC enforces
**Directional Soft-Limit Recovery** at the wire boundary. A live
fault-injection test on `joint_a2` (soft limit 15.0°):

| Command | PLC decision | Plant response |
| :-- | :-- | :-- |
| `joint_a2 = +17.2°` (outward) | **REJECTED** (`rej=SOFT_LIMIT`, `16#0002`) | Holds at 15.0° |
| `joint_a2 = -17.2°` (inward) | **ACCEPTED** | Recovers cleanly back into the envelope |

This validates the fail-closed supervision layer: the PLC refuses any
proposal that would cross the soft limit, while still allowing inward
recovery motion. The same rejection mask also covers `STEP_LIMIT`,
`VEL_LIMIT`, `CRC_ERROR`, `STALE_SEQ`, `TRACKING`, `HW_LIMIT`, and
`SW_LIMIT` (see `reject_reason_strings()` in the C++ package).

### Control-Loop Latency (reference)

> **Reference machine only.** All numbers in this section are from the
> native Ubuntu 24.04 reference machine described in
> [Environment](#environment). They predate v3.1.3. See
> [Protocol Comparison](#protocol-comparison-measured--v40-dockervm)
> and [Results (this machine — detailed, v3.1.2)](#results-this-machine--detailed-v312)
> for the newer Docker/VM numbers, which use different metrics and are
> not directly comparable.

Measured with `tools/latency_full_loop.py` (L2 + L3, after TCP-JSON
optimization).

#### Summary (3 independent runs)

| Stage | Mean | p95 | p99 | Max |
| :-- | --: | --: | --: | --: |
| L1 — OPC UA/TCP read | ~8 ms | ~12 ms | ~20 ms | ~25 ms |
| L2 — ROS + Ruckig | ~6.5 ms | ~12 ms | ~24 ms | ~24 ms |
| L3 — Isaac physics | ~3–13 ms | ~16 ms | ~17 ms | ~17 ms |
| L4 — PLC write | ~4.5 ms | ~6 ms | ~15 ms | ~16 ms |
| **Full loop (L1+L2+L3+L4)** | **~15–25 ms** | **~40 ms** | **~55 ms** | **~80 ms** |

#### Comparison across transports (reference machine, pre-v3.1.3)

> All rows in this table are from the **reference machine,
> pre-v3.1.3**. They use mean/max, not p50/p95. Do not compare
> directly with the VM tables below or with
> [Protocol Comparison](#protocol-comparison-measured--v40-dockervm).

| Transport | Mean | Max | Notes |
| :-- | --: | --: | :-- |
| OPC UA (baseline) | 11.5 ms | 100 ms | Original — tag-by-tag reads |
| TCP-JSON (baseline) | 12.5 ms | 233 ms | Original — Windows GIL noise |
| **TCP-JSON optimized** | **5.2 ms** | **16.3 ms** | Batch + msgpack + `TCP_NODELAY` |

#### Latency Bound Probability (LBP)

| Threshold | LBP |
| :-- | --: |
| ≤ 5 ms | 46.9% |
| ≤ 10 ms | 92.9% |
| ≤ 15 ms | 98.3% |
| ≤ 20 ms | **100%** |
| ≤ 50 ms | 100% |

**Result:** On the reference machine (pre-v3.1.3, native Ubuntu,
60 Hz, batch mode enabled), **100% of full-loop samples stayed under
20 ms**. This remains the canonical reference number. The VM numbers
below and in [Protocol Comparison](#protocol-comparison-measured--v40-dockervm)
are a different environment and are not directly comparable.

See [`docs/latency_comparison.md`](docs/latency_comparison.md) for the full report.

### Bridge Real-Time Behaviour

Measured with the `tick_stats` diagnostic (60 Hz, 10 s window,
`tcp_json` transport, TSC clocksource).

> **Measured before v3.1.2.** These numbers were taken when `tick()` and
> `on_joint_states()` still shared one `SingleThreadedExecutor`. After
> the v3.1.2 change (PLC I/O on a dedicated thread), re-check
> `avg_slow_gap_ms` on your own setup.

| Metric | Value | Notes |
| :-- | :-- | :-- |
| Effective tick rate | 60.0 Hz | `ticks` increments by exactly 600/10 s |
| Slow reads (>200 ms) | 0–1 per 10 s | one per ~10 s, then zero |
| `slow_pct` | 0.00–0.17% | stabilizes under 0.1% after warm-up |
| Median read (`sock_ms`) | 0.2 ms | measured against the same server |
| Slow-read `gap_ms` (GIL wait) | 0.0 | with the shared `SingleThreadedExecutor` |
| Slow-read `sock_ms` (socket wait) | 219–406 ms | server-side cold-start stall |

**Interpretation:** with the GIL-contention fixes of that time, the
bridge sustained a genuine 60 Hz loop. The residual ~0.05% `slow_read`
warnings are **server-side stalls**, not bridge-side timing artifacts.
They are tolerated by `timeout: 1.5` and `watchdog_timeout: 4.0` and do
not cause spurious e-stops or setpoint interruptions.

For comparison, before those fixes:

| Metric | Before | After |
| :-- | :-- | :-- |
| Slow reads (>200 ms) | ~5% | <0.2% |
| Slow-read `gap_ms` (GIL wait) | 200–1000 ms | 0.0 ms |
| Per-tick CPU (1 thread) | ~3.3 ms | <1 ms |
| Spurious e-stops from timeouts | frequent | none |
| Duplicate terminal lines | yes (×2) | no |

### Clock Drift Calibration

Two independent measurements were performed to characterize the clock
behavior between Windows and Linux. The scope is **offset and drift
between the two endpoints**, not the intrinsic oscillator accuracy of
either machine.

Both endpoints use the same clock kind (`perf_counter_ns`), so the
comparison is homogeneous — no mixing of `raw` vs `mono` or wall vs
monotonic.

#### Physical machines (Windows 10 ↔ Ubuntu 24.04)

**Setup:**

| Item | Value |
| :-- | :-- |
| Client | Windows 10, `DESKTOP-7RFMLG3` |
| Reference | Ubuntu 24.04, `Nebras`, `tsc` |
| Peer address | `111.111.111.2:9999` |
| Duration | 299.98 s (~5 minutes) |
| Samples | 97,471 pings |

**Main result:**

| Metric | Value |
| :-- | :-- |
| Packet loss | 0.00 % (0/97,471) |
| Drift (least squares) | **+95.73 ppm** |
| Drift (Theil-Sen) | +95.81 ppm |
| Estimator agreement | 0.082 ppm |
| Drift stability | 1.99 ppm range |
| Quality | `ok` (no warnings) |

**Interpretation:**

- Linux clock runs ~95.7 ppm **faster** than Windows.
- = ~5.74 ms per minute.
- = ~0.344 s per hour.
- = ~8.26 s per day.

**Link quality:**

| Metric | Value |
| :-- | :-- |
| Min RTT | 0.166 ms |
| Median | 0.598 ms |
| p95 | 0.848 ms |
| Max | 1.436 ms |

The hard floor on offset error is `min_rtt / 2 = ±0.083 ms`.

**Allan deviation:**

| τ (s) | adev (ppm) | n |
| --: | --: | --: |
| 1 | 58.22 | 298 |
| 2 | 31.63 | 296 |
| 4 | 15.17 | 292 |
| 8 | 7.69 | 284 |
| 16 | 4.12 | 268 |
| 32 | 1.85 | 236 |
| 64 | 0.92 | 172 |
| 128 | 0.52 | 44 |

Curve falls as 1/√τ → white-noise behavior; clock is stable.

**Correction model:**

```text
offset(t) ≈ offset_at_t0 + drift × (t − t0)
offset(t) ≈ 8,785,337.617 + 0.095728 × (t − t0)   [ms, t in seconds]

local_time = peer_time − offset(t)
```

Achievable correction accuracy: **±0.1 ms over 5 minutes**.

#### QEMU/KVM guest (Windows guest ↔ Ubuntu host)

**Setup:**

| Item | Value |
| :-- | :-- |
| Host | Ubuntu 24.04, TSC clocksource |
| Guest | Windows 10 in QEMU/KVM |
| Duration | 756.7 s |
| Samples | 31,851 pings |

**Main result:**

| Metric | Value |
| :-- | :-- |
| Mean drift | ≈ 80 ppm |
| Min RTT | 1.2 ms |
| Median RTT | 2.0–2.5 ms |
| Max RTT | 4–5 ms |
| Drift stability | unstable (>20 ppm range) |

**Interpretation:**

This number is the **practical timing error of a Windows guest in this VM
configuration**. It includes:

- host TSC stability (good)
- QEMU emulation overhead (dominant)
- vCPU scheduling jitter
- actual Windows clock drift

It does **NOT** measure the intrinsic oscillator drift of the Windows
machine's hardware.

#### Comparison of both setups

| Metric | QEMU/KVM guest | Physical machines | Improvement |
| :-- | :-- | :-- | :-- |
| Min RTT | 1.2 ms | 0.166 ms | 7.2× |
| Median RTT | 2.0–2.5 ms | 0.598 ms | ~4× |
| Fitted drift | ~80 ppm (variable) | 95.73 ppm (const.) | stable now |
| Drift range | > 20 ppm | 1.99 ppm | > 10× |
| Fit residual std | large | 0.030 ms | — |
| Quality | check notes | `ok` | OK |

#### Conclusions

1. The two physical machines drift at a constant rate of **+95.73 ppm**.
2. The Linux clock is consistently **ahead** of the Windows clock.
3. The link between physical machines is clean: 0% loss,
   `min RTT = 0.166 ms`.
4. The drift is stable (range 1.99 ppm over 5 minutes).
5. A single linear correction is sufficient for sessions up to ~10 min.
6. For longer sessions, use `--track` and interpolate.
7. Achievable correction accuracy on physical machines: **±0.1 ms**.
8. For QEMU/KVM guests, the emulation overhead dominates — use physical
   machines for pure oscillator measurement.

#### Recommendations

1. Use the linear model in the physical-machines section for sessions
   ≤ 10 minutes.
2. Switch to `--track` for sessions > 1 hour.
3. Keep NTP/chrony disabled on both machines for pure measurement.
4. Repeat the run 3 times at different times of day to confirm.
5. Store the calibration coefficients with each experiment.
6. For QEMU/KVM: enable `hypervclock`, disable `hpet`, pin vCPUs, then
   re-run.

### Results (this machine — detailed, v3.1.2)

> **Environment: Docker/VM (Ubuntu 24.04, RTX 5060, shared vCPU,
> PLCSIM Advanced V6.0, FastDDS). Not the reference machine.**
> These are the v3.1.2 numbers that serve as the baseline for
> v3.1.3. For the v3.1.3 comparison (batch ON, 120 Hz), see
> [v3.1.3 — PLC batch mode + 120 Hz tuning](#v313--plc-batch-mode--120-hz-tuning-this-machine).

Measured after the v3.1.2 fixes described below.

| Item | Value |
| :-- | :-- |
| OS | Ubuntu 24.04 (Docker) |
| CPU | Shared vCPU |
| GPU | RTX 5060, 8 GB |
| PLC server | PLCSIM Advanced V6.0, TCP/JSON |
| ROS 2 | Jazzy |
| RMW | FastDDS |

**Full-loop latency (1,881 samples, `latency_probe: true`, v3.1.2):**

| Stage | Median | p95 | p99 | Max |
| :-- | --: | --: | --: | --: |
| `queue_delay` | 5.42 ms | 7.41 ms | 8.04 ms | 10.30 ms |
| `read_net` | 6.73 ms | 13.08 ms | 46.32 ms | 118.33 ms |
| `convert_pub` | 0.05 ms | 0.08 ms | 0.10 ms | 0.16 ms |
| `ros_ruckig` | 8.14 ms | 21.81 ms | 75.53 ms | 502.71 ms |
| `isaac_step` | 10.25 ms | 26.11 ms | 30.79 ms | 103575.93 ms |
| `ros_back` | 0.37 ms | 1.83 ms | 2.64 ms | 3.33 ms |
| `write_net` | 12.15 ms | 20.61 ms | 36.79 ms | 132.64 ms |
| **`total_loop`** | **47.20 ms** | **67.28 ms** | **151.49 ms** | **104091.64 ms** |

**LBP (Latency Bound Probability) — this machine (v3.1.2):**

| Threshold | LBP |
| :-- | --: |
| ≤ 20 ms | 0.00% |
| ≤ 30 ms | 5.10% |
| ≤ 40 ms | 37.59% |
| ≤ 50 ms | 63.37% |
| ≤ 80 ms | 96.60% |
| ≤ 100 ms | 97.24% |
| ≤ 200 ms | 99.89% |

**Filtered (remove top 1% outliers):**

| Metric | Value |
| :-- | --: |
| n | 1,863 |
| median | 47.01 ms |
| p95 | 64.51 ms |
| max | 151.49 ms |

**Comparison: before vs after fixes (v3.1.1 → v3.1.2):**

| Stage | Before (v3.1.1) | After (v3.1.2) | Improvement |
| :-- | --: | --: | :-- |
| `queue_delay` | 4.67 ms | 5.42 ms | (measurable now) |
| `read_net` | 6.88 ms | 6.73 ms | −2% |
| `convert_pub` | 0.06 ms | 0.05 ms | −17% |
| `ros_ruckig` | 6.57 ms | 8.14 ms | +24% (unexplained, see below) |
| `isaac_step` | 27.05 ms | 10.25 ms | **−62%** ✅ |
| `ros_back` | 4.66 ms | 0.37 ms | **−92%** ✅ |
| `write_net` | 15.72 ms | 12.15 ms | −23% |
| **`total_loop`** | 67.36 ms | 47.20 ms | **−30%** ✅ |
| LBP ≤ 50 ms | 6.78% | 63.37% | +56.59% ✅ |
| LBP ≤ 80 ms | 75.45% | 96.60% | +21.15% ✅ |

**What changed (v3.1.2):**

1. **`plc_ros_bridge.py` — PLC I/O moved to a dedicated thread**
   (`_io_loop`), separate from the ROS executor. This eliminates the
   contention between `tick()` (PLC I/O) and `on_joint_states()` (ROS
   callback). Result: `ros_back` −92%, `total_loop` −30%.
2. **`plc_ros_bridge.py` — `_last_tick_end_ns`** recorded at the end of
   each `tick()`, so `origin_ns` reflects the end of the previous tick
   (queue delay measurable). Before: `queue_delay = 0.00` (meaningless).
3. **`physics_twin.py` — `rclpy.spin_once()`** moved **before** `step()`
   and `publish_states()`, so a setpoint that arrived since the last
   frame is applied in this frame. Result: `isaac_step` −62%.
4. **`trajectory_twin.py` — `SingleThreadedExecutor`** (was
   `MultiThreadedExecutor`). In a direct comparison MultiThread showed
   higher `ros_ruckig` (10.99 ms vs 8.14 ms) without improving
   `isaac_step`. Note that the v3.1.1 baseline was 6.57 ms, so the net
   change against v3.1.1 is still +24% (see VL-16).
5. **QoS — `BEST_EFFORT` + `depth=1`** on high-rate streams
   (`/plc/cmd_ang`, `/servo_setpoints`, `/joint_states`). Old samples
   are dropped instead of queued.

**Interpretation:**

- The VM is still ~3× slower than the reference machine (47 ms vs
  ~15 ms).
- The dominant remaining contributors are `write_net` (~12 ms) and
  `isaac_step` (~10 ms). Both are tied to the QEMU/KVM environment:
  PLCSIM Advanced API on Windows VM and Isaac Sim physics step on shared
  vCPU.
- `convert_pub` (0.05 ms) and `queue_delay` (5.42 ms) are close to the
  reference machine — the bridge-side code is not the bottleneck.
- `ros_ruckig` went **up** (6.57 → 8.14 ms) between v3.1.1 and v3.1.2,
  although the executor change was meant to reduce its overhead. The
  earlier "(DDS)" attribution was **not verified**. Treat this as an open
  item (VL-16) and re-measure with identical executor and QoS settings
  before drawing conclusions.
- The single outlier (`max = 103575 ms`) is a 103-second stall in
  Isaac Sim (Play/Pause or re-init), not a bridge or PLC issue. Excluded
  from the filtered statistics; its root cause is still open (VL-14).

**Conclusion:** the v3.1.2 fixes reduced median full-loop latency by
30% (67.36 → 47.20 ms) and increased the fraction of samples under
50 ms from 6.78% → 63.37%. The remaining gap to the reference
machine is mostly environmental (VM), not algorithmic.

### v3.1.3 — PLC batch mode + 120 Hz tuning (this machine)

> ⚠️ **These numbers are from the Docker/VM environment**
> (Ubuntu 24.04, RTX 5060, shared vCPU, PLCSIM Advanced V6.0).
> They are **NOT** from the reference machine and are **not directly
> comparable** to the reference numbers shown above (5.2 ms mean,
> 16.3 ms max on native Ubuntu).
>
> The comparison is valid **within this VM environment**: same code,
> same YAML except `poll_hz`, measured before and after v3.1.3.
> The reference machine was not re-measured for v3.1.3.

**Summary:** On this VM, two changes reduced median `cmd_to_feedback` from
**34.60 ms → 18.55 ms (−46%)** and median `total_loop` from
**45.95 ms → 25.72 ms (−44%)**. No changes to the ROS graph or the
Isaac Sim scene.

**What changed**

1. **`windows/plc_server_win.py` — batch mode enabled by default.**
   The previous server issued one PLCSIM API call per tag (`ReadDouble`,
   `WriteBool`, …). The updated server uses `SDataValueByName` +
   `ReadSignals`/`WriteSignals` to read/write **all tags in a single
   API call**. Batch is enabled by default; the environment variable
   `PLC_BATCH=0` disables it. The self-test verifies that the batch
   result matches per-tag reads before enabling.
   `PLC_INSTANCE` overrides the default instance name (default `"296"`);
   `PLC_TIMING` defaults to `"1"` (report every 10 s).

   **Critical fix:** `EPrimitiveDataType` members are .NET primitive
   names (`Double`, `Int32`, `Int16`, `Bool`), not Siemens names
   (`LReal`, `DInt`, `Int`). The previous server failed its self-test
   because it looked for `LReal`/`DInt`/`Int` and fell back to
   per-tag calls. The corrected `_TYPE_NAMES` maps `LReal→Double`,
   `DInt→Int32`, `Int→Int16`.

2. **`config/plc_ros_bridge.yaml`: `poll_hz: 60 → 120`.**
   With batch mode, the bridge completes a tick much faster than
   before (~3 ms of PLC I/O instead of ~15 ms). The previous 60 Hz
   cap left the CPU idle ~13 ms per tick (`queue_delay ≈ 13 ms`).
   At 120 Hz, the same work is spread across twice as many ticks;
   `queue_delay` drops from 13.48 ms to 5.87 ms.

3. **`ros2/analyze_probe.py` and `ros2/test_probe_chain.py` (new).**
   The CSV analyser is now in its own file with a clean p50/p95/p99
   report, LBP table, and a worst-5-rows table. The 10 standalone probe
   tests do not require ROS or Isaac Sim.

**Impact (same environment, same code, same YAML except `poll_hz`)**

| Metric (p50) | batch OFF, 60 Hz | batch ON, 60 Hz | batch ON, 120 Hz |
| :-- | --: | --: | --: |
| `read_net` | 6.04 ms | 1.67 ms | 1.36 ms |
| `write_net` | 13.93 ms | 12.79 ms | 5.28 ms |
| `queue_delay` | 6.33 ms | 13.48 ms | 5.87 ms |
| **`cmd_to_feedback`** | **34.60 ms** | **34.34 ms** | **18.55 ms** |
| `total_loop` | 45.95 ms | 49.69 ms | 25.72 ms |

**Latency Bound Probability (batch ON, 120 Hz, n=1308):**

| Threshold | LBP |
| :-- | --: |
| ≤ 20 ms | 59.17% |
| ≤ 30 ms | 96.33% |
| ≤ 40 ms | 99.85% |
| ≤ 50 ms | 100.00% |

**Remaining bottlenecks (batch ON, 120 Hz, p50):**

| Stage | p50 | Share |
| :-- | --: | --: |
| `isaac_step` | 9.71 ms | 38% |
| `queue_delay` | 5.87 ms | 23% |
| `write_net` | 5.28 ms | 21% |
| `ros_ruckig` | 4.32 ms | 17% |

The next optimization targets are Isaac Sim physics step (headless
mode or GPU passthrough, VL-19) and the network link to the PLC.



### C++ Supervisor & Modbus TCP Architecture (`robot_supervised_control`)

In the latest architecture, both the **C++ `ros2_control` supervisor** (`plc_bridge.cpp`) and the **Isaac Sim digital twin** (`isaac_plant.py`) communicate with a **CODESYS PLC** over **Modbus TCP (Port 5020)** using big-endian register mapping and CRC-32 integrity checks:

| Direction | Modbus Register Type | Start Address | Count | Size | Payload |
| :--- | :--- | --: | --: | --: | :--- |
| **ROS 2 → PLC** | Holding Registers | `0` | `36` | 72 B | Joint proposals (`6×f64`), `seq`, `hb_echo`, `proposal_id`, `state_request`, `flags`, `session_id`, `CRC32` |
| **PLC → ROS 2** | Input Registers | `0` | `96` | 192 B | Actual pos/vel, `plc_heartbeat`, `plc_state`, `decision`, `reject_reason`, `max_step`, `max_vel`, `CRC32` |
| **Isaac → PLC** | Holding Registers | `36` | `64` | 128 B | Simulated joint positions & velocities (`6×f64`), `plant_hb`, status flags, `CRC32` |
| **PLC → Isaac** | Input Registers | `96` | `33` | 66 B | Approved targets (`6×f64`), `plc_hb`, `plc_flags`, `plc_state`, `CRC32` (64 B) + **Suction command** (2 B) |

#### Physics-Based Vacuum Gripper (`SuctionManager` in `isaac_plant.py`)

The Isaac Sim plant includes a multi-cup geometric suction gripper model (`SuctionManager`):
- **Mesh-level contact detection:** Extracts vertex coordinates from `Suction_Cup` prims under `link_6` and computes signed normal distance (`h`) to candidate payloads.
- **Multi-cup engagement:** Attaches the payload via a rigid `UsdPhysics.FixedJoint` only when at least `min_engaged_cups` (default `3`) are within the contact tolerance (`4 mm`) without deep penetration, raising PhysX solver iterations (`32`) to prevent oscillation.
- **Dual control path:** Accepts suction commands either from ROS 2 (`/plc/suction_cmd`) or directly from the PLC via Modbus input register `128`.

#### End-to-End Cycle & Real-Time Timing Benchmark (C++ Supervisor + CODESYS + Isaac Sim 5.1)

To evaluate full-stack deterministic performance under a realistic industrial material-handling workflow, a complete **Glass Plate Pick-Place-Return cycle** (`benchmark_cycle.py`) was executed across the C++ `ros2_control` supervisor, **CODESYS PLC** (10 ms cyclic task over Modbus TCP port `5020`), and **Isaac Sim 5.1** (with gravity enabled and 12-cup geometric suction engagement).

##### Test Environment & Hardware

| Component | Specification |
| :--- | :--- |
| **Host OS & Runtime** | Native Ubuntu 24.04 + Docker Engine (ROS 2 Jazzy, `ROS_DOMAIN_ID=42`) |
| **CPU** | Intel Core i7-14650HX (24 threads) |
| **GPU** | NVIDIA GeForce RTX 5060 Laptop GPU (8 GB VRAM, 55 W TGP) |
| **Simulator** | Isaac Sim 5.1 (`RaytracedLighting`, DLSS Ultra Performance, `TimeStepsPerSecond=50`, ~51 FPS active) |
| **PLC Controller** | CODESYS SoftPLC (`Supervisor_Task_10ms`, Modbus TCP big-endian, IEEE 802.3 CRC-32) |

##### 1. Stage-by-Stage Execution Breakdown

| Stage | Operation Type | Path Distance (m) | Duration (s) | Avg Speed (m/s) | Final TCP Error (mm) |
| :--- | :--- | --: | --: | --: | --: |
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

##### 2. Real-Time Latency & Jitter Percentiles (`P50` / `P90` / `P95` / `P99`)

| Subsystem Metric | Mean | P50 (Median) | P90 | P95 | P99 | Max | Target / Budget |
| :--- | --: | --: | --: | --: | --: | --: | --: |
| **ROS 2 Control Stream Period (`control_period_ms`)** | 20.13 ms | **20.05 ms** | 20.38 ms | 20.41 ms | 20.55 ms | 22.03 ms | 20.00 ms (50 Hz) |
| **PLC Feedback Data Age (`plc_data_age_ms`)** | 7.66 ms | **4.33 ms** | 12.67 ms | 12.68 ms | 12.71 ms | 12.91 ms | < 200.0 ms watchdog |
| **C++ RT Supervisor Cycle (`rt_cycle_us`)** | 59.55 µs | **62.00 µs** | 62.00 µs | 62.00 µs | 62.00 µs | 62.00 µs | < 20,000 µs (0.31% load) |
| **Isaac Sim Physics Bridge Step (`step_ms`)** | 0.171 ms | **0.157 ms** | 0.213 ms | 0.228 ms | 0.292 ms | 1.852 ms | < 16.67 ms (60 FPS budget) |

##### Engineering Conclusions
1. **Deterministic 50 Hz Control Loop:** The trajectory streamer maintained a median period of **20.05 ms** with a `P99` jitter of only **+0.55 ms** (`20.55 ms`), keeping worst-case latency (`22.03 ms`) nearly an order of magnitude below the `200 ms` communication-loss watchdog.
2. **Negligible C++ Supervisor Overhead:** The lock-free triple-buffered `RtExecutor` completed CRC-32 validation, safety guard checks, and step clamping in **62.0 µs (`P50`–`Max`)** — consuming **0.31%** of the 20 ms cycle budget with zero RT overruns.
3. **Lightweight Simulation Step:** Caching DOF target tensors and decoupling Modbus socket I/O reduced the Isaac Sim `on_physics_step` Python execution overhead to **0.157 ms (`P50`)** and **0.292 ms (`P99`)**, sustaining **~51 FPS** during full articulated motion and multi-cup contact evaluation on a 55 W mobile GPU.
4. **Zero Faults Under Full Cycle Load:** Across the entire `9.593 m` trajectory, `crc_errors = 0`, `hb_timeouts = 0`, `violation_trips = 0`, and `io_overruns = 0`.
