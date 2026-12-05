# Failure-Mode Analysis: robot_supervised_control

Revision 1.0. Scope: the ROS 2 supervised-control stack (`RobotCartesianRtController`,
`RobotSupervisorSystem`, `RtExecutor`, `PlcBridge`) and the Isaac Sim plant bridge
(`isaac_plant.py`).

## 0. Scope and non-claims

- This is an analysis of **software failure modes** and how the stack detects and
  reacts to them. It is **not** a functional-safety certification (IEC 61508 /
  ISO 13849 / IEC 62061).
- Safety-rated stops (E-Stop chain, STO, safe-torque-off) must live in certified
  hardware or the safety program of the PLC. Nothing in this stack may be the only
  path to a safe state.
- The PLC program (SCL) is outside the scope of this document. Items tagged
  **[PLC]** are *requirements on the PLC* that must be verified on PLCSIM or real
  hardware. They are not claims about the PLC.

## 1. Authority model

- ROS **proposes**; the PLC **decides**. Every proposal is validated again by the
  PLC (CRC, protocol version, session, sequence, step, velocity, soft limits).
- ROS may only become **more conservative** than the PLC (rule R-04): an E-Stop
  request is forwarded even on a stale command or degraded link, while every
  enabling request requires a healthy, fresh link.
- Enable is never resumed automatically: after a fault, E-Stop, link loss, or
  violation trip, the operator must release and re-issue the enable request
  (rule R-12 and the violation latch).

## 2. Timing parameters (defaults)

| Parameter | Value | Where |
|---|---|---|
| RT / I/O loop period | 20 ms | `period_s` |
| PLC heartbeat timeout | 100 ms | `hb_timeout_s` |
| Command staleness timeout | 100 ms | `cmd_stale_timeout_s` |
| Snap7 recv / send timeout | 40 ms (enforced <= hb_timeout / 2) | `recv/send_timeout_ms` |
| Consecutive CRC errors before invalidation | 3 | `max_consecutive_crc_errors` |
| Violation guard (production example) | 3 consecutive frames | `max_consecutive_violations` |
| Hardware ERROR after link loss | 200 ms | `comm_loss_tolerance_s` |
| Reconnect backoff | 100 ms to 2 s | `reconnect_min/max_ms` |
| Isaac plant: PLC freshness / physics stale | 150 ms / 100 ms | `PLC_HB_TIMEOUT_S`, `PHYSICS_STALE_S` |

Approximate ROS-side detection latency (to be **measured**, see section 6):
frozen PLC heartbeat ~120 ms, 3 corrupt frames ~80 ms, stale command ~120 ms,
RT thread hang ~100 ms plus one read cycle, hardware ERROR ~200 ms after link loss.

## 3. Failure modes

Status legend: **Covered** = automated test exists. **Partial** = logic tested,
end-to-end not. **Gap** = no test or no reaction. **By design** = intentional.

### A. Communication

| ID | Failure | Detection | Reaction | Test | Status |
|---|---|---|---|---|---|
| A1 | TCP link lost / cable pulled | Read/write error in `PlcBridge` tears the client down; invalid frame published | State invalidated, safe proposal, `comm_ok=0`, controller holds and discards queued targets, hardware ERROR after tolerance, final safe frame attempted on stop | `ReconnectNeverSendsFrameFromPreviousSession`, controller comm-loss test | Covered (SW); HIL missing |
| A2 | Snap7 call blocks inside the I/O thread | Timeouts <= hb/2 enforced by `configure()`; RT thread re-evaluates freshness on the same frame | `hb_fresh=false`, `comm_ok=0`. The safe proposal is produced but **cannot be delivered while I/O is blocked**: the PLC watchdog is the final defence | `ConfigureRejectsTransportTimeoutsAboveHalfHeartbeat` | Partial |
| A3 | Corrupted frames | CRC32 + protocol version; N consecutive errors | Safe proposal, counted | `ThreeConsecutiveCrcErrors...`, bit-flip tests, golden vectors | Covered |
| A4 | NaN / Inf in feedback | `isfinite` checks in `ingest_feedback` | State invalidated, safe proposal | `NonFiniteFeedbackForcesSafeProposal` | Covered |
| A5 | Frame from a previous session after reconnect | Random odd `session_id` per connection; I/O thread sends only current-session frames; echo gate | Stale frame never sent | `ReconnectNeverSendsFrame...`, `SessionEchoGate...` | Covered |
| A6 | Empty or wrong DB | CRC fails on an all-zero frame; size check | Treated as CRC / read error | `AllZeroFrameIsRejected` | Covered (size mismatch untested) |
| A7 | Duplicate / out-of-order proposals | Monotonic `seq`, one write per `seq` | PLC rejects with `STALE_SEQ` | `SequenceAndHeartbeatEchoNeverGoBackwards` | Covered |

### B. PLC

| ID | Failure | Detection | Reaction | Test | Status |
|---|---|---|---|---|---|
| B1 | PLC stopped or frozen | Heartbeat unchanged for > hb_timeout | `hb_fresh=false`, safe proposal, `comm_ok=0` | `FrozenHeartbeatStopsEnable` | Covered |
| B2 | PLC in FAULT / ESTOP / LOST | `plc_state` exported; controller moves only in READY/RUNNING | Hold + discard; supervisor requires falling edge on `axis_enable` (R-12) | Controller hold tests | Partial: supervisor state machine untested |
| B3 | PLC publishes `max_step <= 0` or NaN | Validated every cycle | Fail closed, no Enable | `ZeroStepBudgetFailsClosed` | Covered |
| B4 | PLC does not echo `session_id` | Echo gate (`require_session_echo`) | No Enable | `SessionEchoGateBlocksEnable...` | Covered |
| B5 | PLC keeps rejecting proposals | `decision` / `reject_reason` logged | **None** (no escalation) | none | Gap |

### C. ROS software

| ID | Failure | Detection | Reaction | Test | Status |
|---|---|---|---|---|---|
| C1 | RT thread hangs or dies | `rt_thread_alive()` pulse | `comm_ok=0`, hardware ERROR after tolerance; I/O thread has no new `seq` to send, so the PLC sees silence | `RtThreadPulseTracksLiveness` (decision logic only) | Partial |
| C2 | Controller manager stops calling `write()` | Command age > staleness timeout | Safe proposal | `StaleCommandDropsEnable` | Covered |
| C3 | Controller stops publishing or dies | n/a | Position commands stay constant: robot holds the last step-limited command | n/a | By design |
| C4 | NaN / Inf joint command | `isfinite` in `write()` and `build_proposal()` | `valid=false` / proposal = actual pose | none direct | Partial |
| C5 | Command exceeds step budget or soft limits | Clamp in `build_proposal()` (directional soft limit, R-18) | Clamped, `cmd_clamps` counted | `StepBudgetClamps...`, `SoftLimitClamps...` | Covered |
| C6 | Target received during an outage executes after recovery | Pending buffers cleared whenever motion is not allowed and on the rising edge | Never executed | 2 controller tests | Covered |
| C7 | Malformed target (NaN, zero quaternion, wrong frame, joints out of limits, old stamp) | Callback validation + IK-result limit check | Rejected with warning | 6 controller tests | Covered (age check untested) |
| C8 | Ruckig error or non-finite output | Result code + `isfinite` | Sync to actual state | none | Gap |
| C9 | Velocity / tracking violation | Per-frame check against PLC `max_vel` | N consecutive: Enable withdrawn and **latched** until the operator releases the request | `ViolationGuard...` (3 tests) | Covered |
| C10 | Sustained RT deadline overruns | `overruns`, `max_cycle_us` | **Monitoring only** | none | Gap |
| C11 | Unsafe configuration | `production_mode` refuses weak profiles | Refuses to start | `ProductionMode...` (4 tests) | Covered (supervisor-level checks untested) |
| C12 | Process killed (SIGKILL, segfault) or host power loss | Impossible in-process | No final safe frame; **the PLC watchdog is the only defence** | none | PLC-dependent |
| C13 | Wall-clock jump (NTP) | Only `steady_clock` is used | No effect | n/a | By design |
| C14 | Old TX frame delivered after a long stall of the I/O thread | none: frames are not age-checked before sending | Frame is validated by the PLC (session, seq, step, bumpless) | none | Gap |

### D. Plant / simulation (Isaac)

| ID | Failure | Detection | Reaction | Test | Status |
|---|---|---|---|---|---|
| D1 | Physics step paused or hung | `PHYSICS_STALE_S`: `ready` dropped and heartbeat frozen | PLC raises FAULT after its plant-live timeout **[PLC]** | none | Gap |
| D2 | Plant I/O thread blocked | Monotonic freshness checked inside the physics step | Hold, discard targets | `test_blocked_io_thread_still_triggers_watchdog` | Covered |
| D3 | Bad or stale PLC frame | CRC + finite check; bad frames never refresh timestamps | Hold, discard targets | `TestCrcAndFreshness` | Covered |
| D4 | `plant_ready` / `plant_homed` are stubs | n/a | Simulation only: must come from real drive / safety-relay status | n/a | Sim only |

### E. Operator

| ID | Failure | Detection | Reaction | Test | Status |
|---|---|---|---|---|---|
| E1 | E-Stop requested while link is degraded | Forwarded without a link check (R-04) | PLC receives the request whenever the transport works | `EstopRequestIsForwarded...`, `EstopStillForwarded...` | Covered at `RtExecutor`; supervisor `write()` path untested |
| E2 | Enable held across a fault | Falling edge required (R-12) | No automatic resume | none | Gap (supervisor untested) |

## 4. Requirements on the PLC **[PLC]**

1. **P-1 ROS-alive watchdog.** If proposals (`seq` / `hb_echo`) stop for `T_ros_live`,
   the PLC must hold or fault on its own. This is the only protection against
   A2, C1, C12.
2. **P-2 Independent validation.** CRC, version, session, `seq`, step, velocity,
   soft limits, bumpless transfer. Never rely on ROS-side clamping.
3. **P-3 Session echo.** Copy `DB100.session_id` into `DB101.session_id`
   (prerequisite for `require_session_echo`).
4. **P-4 Consistent budgets.** Publish `max_step` / `max_vel` that match the limits
   the PLC itself enforces.
5. **P-5 Safety functions in the safety layer.** E-Stop and STO must not depend on
   this stack.
6. **P-6 Latched states.** FAULT / ESTOP leave only through an explicit reset
   request.
7. **P-7 Measured reaction time.** `T_ros_live` and the PLC's stop reaction must be
   measured and recorded (section 6).

## 5. Open gaps (priority order)

1. `RobotSupervisorSystem` has **no tests**: request state machine, R-04 on link loss,
   R-12 falling edge, `link_ok` with `rt_alive`, `on_init` rejections. Needs a
   transport-injection seam for the `rt_` member.
2. PLC watchdog reaction time is unmeasured (A2, C1, C12).
3. No hardware-in-the-loop run (PLCSIM or real PLC) of the scenarios in section 6.
4. B5: no escalation when the PLC rejects proposals persistently.
5. C14: TX frames are not age-checked before the I/O thread sends them.
6. C10: sustained overruns have no policy (e.g. withdraw Enable above a threshold).
7. D1 and C8 have no automated test.
8. The tracking-violation estimate assumes the nominal period between frames.

## 6. Commissioning verification (PLCSIM / HIL)

Record the measured time from the injected fault to PLC safe state for each row.

| # | Procedure | Expected result |
|---|---|---|
| V1 | Pull the network cable during motion | Robot holds; PLC enters its safe state within `T_ros_live`; ROS reports `comm_ok=0` then hardware ERROR |
| V2 | Put the PLC in STOP during motion | ROS: `hb_timeouts` increments, no Enable sent; no motion after PLC restart until the operator re-issues enable |
| V3 | `kill -9` the ROS process during motion | PLC watchdog stops motion (C12). Record the time |
| V4 | `kill -STOP`, wait > `T_ros_live`, then `kill -CONT` | PLC stays in FAULT; any stale frame sent after resume is rejected (C14); no motion without operator reset |
| V5 | Suspend the RT thread under gdb | `rt_alive=0`, `comm_ok=0`, hardware ERROR; PLC watchdog trips |
| V6 | Block the I/O thread (firewall drop on the PLC port) | Recv/send timeouts fire within 40 ms; `comm_ok=0` within ~120 ms |
| V7 | Inject velocity above limit for 3+ frames | Enable withdrawn; no resume while the request stays up; resume only after release and re-request |
| V8 | Press E-Stop with the link degraded | PLC receives the E-Stop request when the transport works |
| V9 | Start with `production_mode=true` and each property removed one by one | Start is refused every time |
| V10 | Replay the golden frames (`kGoldenProposal`, `kGoldenFeedback`) into the PLC test DB | PLC accepts the proposal and produces the feedback byte-for-byte |
