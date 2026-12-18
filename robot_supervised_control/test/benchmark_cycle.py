#!/usr/bin/env python3
import json
import math
import socket
import struct
import threading
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from control_msgs.msg import DynamicJointState
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, Bool

JOINT_NAMES = ['joint_a1', 'joint_a2', 'joint_a3', 'joint_a4', 'joint_a5', 'joint_a6']
TOOL_OFFSET_X = 0.195
TOOL_FRAME_RY_DEG = 90.0

CRUISE_SPEED_MPS = 0.85
STREAM_HZ = 50.0

SEGMENTS = [
    ("traj", "Approach Line", [
        [2.291, 0.000, 2.000,  164.8,  88.0,  164.8],
        [2.151, 0.105, 0.834, -179.9,   0.0, -174.8],
    ], 0.35),
    ("suction", True, 0.2),
    ("traj", "Pick Plate", [
        [2.153, 0.109, 0.699, -180.0,  -0.6, -174.8],
    ], 0.15),
    ("wait", "Grip Settle", 0.5),
    ("traj", "Lift Plate", [
        [2.151, 0.105, 0.834, -179.9,   0.0, -174.8],
    ], 0.20),
    ("traj", "Transfer to StackL", [
        [2.130, 0.546, 1.225,  179.8,  -1.7, -162.8],
        [1.572, 1.183, 1.482, -170.5,   9.2, -161.8],
        [0.889, 1.400, 2.1, -111.6,   4.1, -102.3],
        [0.848, 1.737, 1.4,  -98.7,  -1.6, -101.1],
        [-0.107, 2.323, 1.273, -99.9,  -1.2,  -50.1],
    ], CRUISE_SPEED_MPS),
    ("suction", False, 0.6),
    ("traj", "Return to Line", [
        [0.728, 1.805, 1.416, -100.6,  -3.9,  -92.5],
        [0.771, 1.300, 1.683, -158.2,  10.1, -111.8],
        [2.130, 0.546, 1.225,  179.8,  -1.7, -162.8],
        [2.151, 0.105, 0.834, -179.9,   0.0, -174.8],
    ], CRUISE_SPEED_MPS),
]

# ── Persistent Modbus socket (fix #1) ──────────────────────────────
_suction_sock = None
_suction_tid = 0
_suction_lock = threading.Lock()

def send_modbus_suction(state: bool):
    global _suction_sock, _suction_tid
    with _suction_lock:
        try:
            if _suction_sock is None:
                _suction_sock = socket.create_connection(("127.0.0.1", 5020), timeout=0.5)
                _suction_sock.settimeout(0.5)
                _suction_sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            _suction_tid = (_suction_tid + 1) & 0xFFFF
            val = 1 if state else 0
            pkt = struct.pack(">HHHBBHHBH", _suction_tid, 0, 9, 1, 16, 100, 1, 2, val)
            _suction_sock.sendall(pkt)
            _suction_sock.recv(12)
        except Exception as e:
            print(f"[WARN] Modbus suction write failed: {e}")
            try:
                if _suction_sock is not None:
                    _suction_sock.close()
            except Exception:
                pass
            _suction_sock = None

def _euler_to_mat(rx, ry, rz):
    cx, sx = math.cos(rx), math.sin(rx)
    cy, sy = math.cos(ry), math.sin(ry)
    cz, sz = math.cos(rz), math.sin(rz)
    Rx = np.array([[1.0, 0.0, 0.0], [0.0, cx, -sx], [0.0, sx, cx]])
    Ry = np.array([[cy, 0.0, sy], [0.0, 1.0, 0.0], [-sy, 0.0, cy]])
    Rz = np.array([[cz, -sz, 0.0], [sz, cz, 0.0], [0.0, 0.0, 1.0]])
    return Rz @ Ry @ Rx

def _mat_to_euler_deg(R):
    sy = math.hypot(R[0, 0], R[1, 0])
    if sy > 1e-6:
        rx = math.atan2(R[2, 1], R[2, 2])
        ry = math.atan2(-R[2, 0], sy)
        rz = math.atan2(R[1, 0], R[0, 0])
    else:
        rx = math.atan2(-R[1, 2], R[1, 1])
        ry = math.atan2(-R[2, 0], sy)
        rz = 0.0
    return [math.degrees(rx), math.degrees(ry), math.degrees(rz)]

def _euler_deg_to_quat(rx_d, ry_d, rz_d):
    r, p, y = math.radians(rx_d)*0.5, math.radians(ry_d)*0.5, math.radians(rz_d)*0.5
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return np.array([
        sr*cp*cy - cr*sp*sy,
        cr*sp*cy + sr*cp*sy,
        cr*cp*sy - sr*sp*cy,
        cr*cp*cy + sr*sp*sy
    ], dtype=float)

def _slerp(q0, q1, t):
    dot = float(np.dot(q0, q1))
    if dot < 0.0:
        q1 = -q1
        dot = -dot
    if dot > 0.9995:
        res = q0 + t * (q1 - q0)
        return res / np.linalg.norm(res)
    theta_0 = math.acos(np.clip(dot, -1.0, 1.0))
    sin_theta_0 = math.sin(theta_0)
    theta = theta_0 * t
    s0 = math.cos(theta) - dot * math.sin(theta) / sin_theta_0
    s1 = math.sin(theta) / sin_theta_0
    return (s0 * q0) + (s1 * q1)

def _catmull_rom(p0, p1, p2, p3, t):
    t2 = t * t
    t3 = t2 * t
    return 0.5 * (
        (2.0 * p1) +
        (-p0 + p2) * t +
        (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3) * t2 +
        (-p0 + 3.0 * p1 - 3.0 * p2 + p3) * t3
    )

def _tf(x, y, z, rx=0.0, ry=0.0, rz=0.0):
    T = np.eye(4, dtype=float)
    T[:3, :3] = _euler_to_mat(rx, ry, rz)
    T[:3, 3] = [x, y, z]
    return T

def fk_tcp(q_rad):
    a1, a2 = 0.35015, -0.05506
    c1, c2, c3 = 0.75019, 1.24990, 1.49995
    c4 = 0.23000 + TOOL_OFFSET_X
    T = (_tf(0, 0, 0, rz=q_rad[0]) @ _tf(a1, 0, c1, ry=q_rad[1]) @
         _tf(0, 0, c2, ry=q_rad[2]) @ _tf(0, 0, -a2, rx=-q_rad[3]) @
         _tf(c3, 0, 0, ry=q_rad[4]) @ _tf(0, 0, 0, rx=-q_rad[5]) @ _tf(c4, 0, 0))
    R = T[:3, :3] @ _euler_to_mat(0.0, math.radians(TOOL_FRAME_RY_DEG), 0.0)
    return T[:3, 3], _mat_to_euler_deg(R)

class SmoothSeqRunner(Node):
    def __init__(self):
        super().__init__('smooth_pick_and_place')
        self._lock = threading.Lock()
        self.q = [0.0]*6
        self.dq = [0.0]*6
        self.js_ok = False
        self.plc_state = -1
        self.axis_en = False
        self._keep_enabled = False
        self.loop_ms, self.age_ms, self.rt_us, self.stages = [], [], [], []
        self._last_pub_t = None

        self.pose_pub = self.create_publisher(PoseStamped, '/robot_cartesian_controller/target_pose', 10)
        self.en_pub = self.create_publisher(Float64MultiArray, '/safety_enable_controller/commands', 10)
        self.estop_pub = self.create_publisher(Float64MultiArray, '/safety_estop_controller/commands', 10)
        self.rst_pub = self.create_publisher(Float64MultiArray, '/safety_reset_controller/commands', 10)
        self.suc_pub = self.create_publisher(Bool, '/plc/suction_cmd', 10)

        qos = QoSProfile(depth=10, reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(JointState, '/joint_states', self._on_js, qos)
        self.create_subscription(DynamicJointState, '/dynamic_joint_states', self._on_dyn, qos)

    def _on_js(self, msg):
        pm = dict(zip(msg.name, msg.position))
        vm = dict(zip(msg.name, msg.velocity)) if msg.velocity else {}
        with self._lock:
            for i, n in enumerate(JOINT_NAMES):
                if n in pm: self.q[i] = float(pm[n])
                if n in vm: self.dq[i] = float(vm[n])
            self.js_ok = True

    def _on_dyn(self, msg):
        with self._lock:
            for jn, iv in zip(msg.joint_names, msg.interface_values):
                if jn == "safety":
                    for k, v in zip(iv.interface_names, iv.values):
                        if k == "plc_state": self.plc_state = int(round(v))
                        elif k == "plc_axis_enable": self.axis_en = v > 0.5
                        elif k == "data_age_s" and v < 10.0: self.age_ms.append(float(v) * 1000.0)
                        elif k == "max_cycle_us" and v > 0: self.rt_us.append(float(v))

    def pub_f64(self, pub, val):
        m = Float64MultiArray(); m.data = [float(val)]; pub.publish(m)

    def _keep_alive_enable(self):
        # Fix #2: send falling edge (0.0) once when transitioning into FAULT/LOST
        prev_bad = False
        while self._keep_enabled and rclpy.ok():
            with self._lock:
                st = self.plc_state
            if st == 7:  # ESTOP latched → stop keep-alive
                self._keep_enabled = False
                break
            if st in (6, 8) and not prev_bad:
                # FAULT or LOST: clear require_enable_falling_edge_ in C++
                self.pub_f64(self.en_pub, 0.0)
                prev_bad = True
                time.sleep(0.15)
            self.pub_f64(self.en_pub, 1.0)
            if st in (4, 5):
                prev_bad = False
            time.sleep(0.2)

    def unlock_plc(self):
        print("[SEQ] Unlocking & enabling PLC...")
        self.pub_f64(self.estop_pub, 0.0)
        self.pub_f64(self.en_pub, 0.0)
        time.sleep(0.15)
        self.pub_f64(self.rst_pub, 1.0)
        time.sleep(0.25)
        self.pub_f64(self.rst_pub, 0.0)
        time.sleep(0.15)

        self._keep_enabled = True
        threading.Thread(target=self._keep_alive_enable, daemon=True).start()

        t0 = time.monotonic()
        while time.monotonic() - t0 < 6.0:
            with self._lock:
                if self.plc_state in (4, 5) and self.axis_en:
                    print(f"[SEQ] PLC Ready (state={self.plc_state})")
                    return True
            time.sleep(0.05)
        print(f"[ERR] PLC failed to reach RUNNING (state={self.plc_state})")
        return False

    def _publish_pose(self, pos, quat):
        now = time.monotonic()
        if self._last_pub_t is not None and (now - self._last_pub_t) < 0.2:
            self.loop_ms.append((now - self._last_pub_t) * 1000.0)
        self._last_pub_t = now
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = float(pos[0]), float(pos[1]), float(pos[2])
        msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w = (
            float(quat[0]), float(quat[1]), float(quat[2]), float(quat[3])
        )
        self.pose_pub.publish(msg)

    def execute_smooth_segment(self, name, waypoints, speed_mps):
        t_seg0 = time.monotonic()
        with self._lock:
            q_cur = list(self.q)
        start_xyz, start_rpy = fk_tcp(q_cur)

        pts = [np.array(start_xyz, dtype=float)] + [np.array(w[:3], dtype=float) for w in waypoints]
        quats = [_euler_deg_to_quat(*start_rpy)] + [_euler_deg_to_quat(*w[3:]) for w in waypoints]

        seg_lengths = [float(np.linalg.norm(pts[i+1] - pts[i])) for i in range(len(pts)-1)]
        total_len = sum(seg_lengths)
        if total_len < 0.002:
            return True

        total_time = max(0.4, (total_len / speed_mps) * 1.05)
        dt = 1.0 / STREAM_HZ
        steps = max(2, int(total_time / dt))

        cum_dist = [0.0]
        for L in seg_lengths:
            cum_dist.append(cum_dist[-1] + L)

        ext_pts = [pts[0]] + pts + [pts[-1]]

        print(f"[TRAJ] {name}: dist={total_len:.2f}m, duration={total_time:.2f}s ({steps} samples)")
        t_start = time.monotonic()

        for step in range(1, steps + 1):
            if not rclpy.ok():
                return False
            with self._lock:
                st = self.plc_state
            if st not in (4, 5):
                print(f"[ESTOP/ABORT] Aborted at state={st}! Keeping glass gripped.")
                return False
            tau = step / float(steps)
            s = 10.0 * (tau**3) - 15.0 * (tau**4) + 6.0 * (tau**5)
            target_d = s * total_len

            idx = 0
            while idx < len(seg_lengths) - 1 and target_d > cum_dist[idx + 1]:
                idx += 1
            seg_len = seg_lengths[idx]
            local_u = (target_d - cum_dist[idx]) / seg_len if seg_len > 1e-6 else 1.0
            local_u = np.clip(local_u, 0.0, 1.0)

            pos_interp = _catmull_rom(ext_pts[idx], ext_pts[idx+1], ext_pts[idx+2], ext_pts[idx+3], local_u)
            quat_interp = _slerp(quats[idx], quats[idx+1], local_u)
            self._publish_pose(pos_interp, quat_interp)

            next_t = t_start + step * dt
            sleep_t = next_t - time.monotonic()
            if sleep_t > 0:
                time.sleep(sleep_t)

        final_pos = pts[-1]
        final_quat = quats[-1]
        last_progress_t = time.monotonic()
        best_err = 999.0
        err = 0.0
        while rclpy.ok():
            with self._lock:
                st = self.plc_state
                q_now = list(self.q)
                max_vel = max(abs(v) for v in self.dq)
            if st not in (4, 5):
                print(f"[ESTOP/ABORT] PLC state={st} during settle! Keeping glass gripped.")
                return False
            self._publish_pose(final_pos, final_quat)
            p_now, _ = fk_tcp(q_now)
            err = float(np.linalg.norm(final_pos - p_now))
            if err <= 0.012 and max_vel < 0.025:
                dur = time.monotonic() - t_seg0
                self.stages.append({"stage": name, "dist_m": round(total_len, 3), "time_s": round(dur, 3), "err_mm": round(err*1000, 2)})
                print(f"[OK]   {name} completed in {dur:.2f}s (final err={err*1000:.1f}mm)")
                return True
            if err < best_err - 0.002 or max_vel > 0.02:
                best_err = min(best_err, err)
                last_progress_t = time.monotonic()
            elif time.monotonic() - last_progress_t > 3.0:
                print(f"[ABORT] {name} stalled (err={err*1000:.1f}mm). Keeping glass gripped!")
                return False
            time.sleep(0.02)
        return False


def main():
    global _suction_sock
    rclpy.init()
    node = SmoothSeqRunner()

    # Fix #3: SingleThreadedExecutor for clean shutdown
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    try:
        while not node.js_ok and rclpy.ok():
            time.sleep(0.05)
        if not node.unlock_plc():
            return
        time.sleep(0.3)

        for item in SEGMENTS:
            if item[0] == "traj":
                if not node.execute_smooth_segment(item[1], item[2], item[3]):
                    break
            elif item[0] == "suction":
                m = Bool(); m.data = item[1]; node.suc_pub.publish(m); send_modbus_suction(item[1])
                print(f"[GRIP] Suction {'ON' if item[1] else 'OFF'}")
                time.sleep(item[2])
            elif item[0] == "wait":
                time.sleep(item[2])

        print("[SEQ] Smooth cycle finished successfully.")
        def _st(arr):
            if not arr: return {}
            a = np.array(arr)
            return {k: round(float(v), 2) for k, v in [
                ("mean", np.mean(a)), ("p50", np.percentile(a, 50)),
                ("p90", np.percentile(a, 90)), ("p95", np.percentile(a, 95)),
                ("p99", np.percentile(a, 99)), ("max", np.max(a))
            ]}
        rep = {
            "total_time_s": round(sum(s["time_s"] for s in node.stages), 3),
            "stages": node.stages,
            "control_period_ms": _st(node.loop_ms),
            "plc_data_age_ms": _st(node.age_ms),
            "rt_cycle_us": _st(node.rt_us),
        }
        print("\n=== BENCHMARK REPORT (P50 / P90 / P95 / P99) ===")
        print(json.dumps(rep, indent=2))
        with open("/workspace/cycle_metrics.json", "w") as jf:
            json.dump(rep, jf, indent=2)
    except KeyboardInterrupt:
        print("\n[SEQ] Aborted by user.")
    finally:
        node._keep_enabled = False
        time.sleep(0.3)  # let keep-alive thread exit its sleep
        executor.shutdown()
        spin_thread.join(timeout=1.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if _suction_sock is not None:
            try: _suction_sock.close()
            except Exception: pass
            _suction_sock = None


if __name__ == '__main__':
    main()
