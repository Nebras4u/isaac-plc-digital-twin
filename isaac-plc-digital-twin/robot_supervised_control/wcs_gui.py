#!/usr/bin/env python3
"""WCS Control & Calibration GUI — v7 (Integrated with RobotCartesianRtController + Suction Gripper)."""
import json
import math
import os
import threading
import time
import tkinter as tk
from tkinter import ttk

import numpy as np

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
    r, p, y = math.radians(rx_d) * 0.5, math.radians(ry_d) * 0.5, math.radians(rz_d) * 0.5
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from control_msgs.msg import DynamicJointState
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, Bool

JOINT_NAMES = ['joint_a1', 'joint_a2', 'joint_a3', 'joint_a4', 'joint_a5', 'joint_a6']
GUI_REFRESH_MS = 100
DEFAULT_JOG_STEP_M = 0.02
CALIB_FILE = "/workspace/robot_supervised_control/config/calibration_points.json"

# Must match PlcState in supervisor_protocol.hpp.
PLC_STATE_NAMES = {
    0: "BOOT", 1: "COMM_WAIT", 2: "IDLE", 3: "ENABLING",
    4: "READY", 5: "RUNNING", 6: "FAULT", 7: "ESTOP", 8: "LOST"
}

TOOL_FRAME_RY_DEG = 90.0
MAX_JS_AGE_S = 0.5

def _tf(x, y, z, rx=0.0, ry=0.0, rz=0.0):
    T = np.eye(4, dtype=float)
    T[:3, :3] = _euler_to_mat(rx, ry, rz)
    T[:3, 3] = [x, y, z]
    return T

def forward_kinematics_tcp(q_rad, tool_offset_x=0.195):
    """Exact FK matching RobotKinematics (OPW parameters + gripper TCP)."""
    a1, a2 = 0.35015, -0.05506
    c1, c2, c3 = 0.75019, 1.24990, 1.49995
    c4 = 0.23000 + tool_offset_x
    T = (
        _tf(0.0, 0.0, 0.0, rz=q_rad[0])
        @ _tf(a1, 0.0, c1, ry=q_rad[1])
        @ _tf(0.0, 0.0, c2, ry=q_rad[2])
        @ _tf(0.0, 0.0, -a2, rx=-q_rad[3])
        @ _tf(c3, 0.0, 0.0, ry=q_rad[4])
        @ _tf(0.0, 0.0, 0.0, rx=-q_rad[5])
        @ _tf(c4, 0.0, 0.0)
    )
    xyz = T[:3, 3].tolist()
    R = T[:3, :3] @ _euler_to_mat(0.0, math.radians(TOOL_FRAME_RY_DEG), 0.0)
    rpy = _mat_to_euler_deg(R)
    return xyz, rpy


class WcsGuiNode(Node):
    def __init__(self):
        super().__init__('wcs_gui')
        self._lock = threading.RLock()
        self._actual_joints = [0.0] * 6
        self._actual_stamp = 0.0
        self._comm_ok = False
        self._plc_state = -1
        self._axis_enabled = False
        self._tool_offset_x = 0.195
        self._last_target_wcs = None

        self.pose_pub = self.create_publisher(PoseStamped, '/robot_cartesian_controller/target_pose', 10)
        self.joint_pub = self.create_publisher(Float64MultiArray, '/robot_cartesian_controller/target_joints', 10)
        self.enable_pub = self.create_publisher(Float64MultiArray, '/safety_enable_controller/commands', 10)
        self.estop_pub = self.create_publisher(Float64MultiArray, '/safety_estop_controller/commands', 10)
        self.reset_pub = self.create_publisher(Float64MultiArray, '/safety_reset_controller/commands', 10)
        self.suction_pub = self.create_publisher(Bool, '/plc/suction_cmd', 10)

        stream_qos = QoSProfile(depth=10, reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(JointState, '/joint_states', self._on_js, stream_qos)
        self.create_subscription(DynamicJointState, '/dynamic_joint_states', self._on_dyn_js, stream_qos)

    def _on_js(self, msg):
        m = dict(zip(msg.name, msg.position))
        with self._lock:
            for i, n in enumerate(JOINT_NAMES):
                if n in m and math.isfinite(m[n]):
                    self._actual_joints[i] = float(m[n])
            self._actual_stamp = self.get_clock().now().nanoseconds / 1e9

    def _on_dyn_js(self, msg):
        with self._lock:
            for j_name, iv in zip(msg.joint_names, msg.interface_values):
                if j_name == "safety":
                    for k, v in zip(iv.interface_names, iv.values):
                        if k == "comm_ok": self._comm_ok = v > 0.5
                        elif k == "plc_state": self._plc_state = int(round(v))
                        elif k == "plc_axis_enable": self._axis_enabled = v > 0.5

    def get_current_tcp(self):
        with self._lock:
            q = list(self._actual_joints)
            off = self._tool_offset_x
        return forward_kinematics_tcp(q, off)

    def send_cartesian_pose(self, x, y, z, roll_deg, pitch_deg, yaw_deg):
        qx, qy, qz, qw = _euler_deg_to_quat(roll_deg, pitch_deg, yaw_deg)
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = float(x), float(y), float(z)
        msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w = float(qx), float(qy), float(qz), float(qw)
        self.pose_pub.publish(msg)
        with self._lock:
            self._last_target_wcs = [x, y, z, roll_deg, pitch_deg, yaw_deg]

    def joints_fresh(self):
        with self._lock:
            stamp = self._actual_stamp
        if stamp <= 0.0:
            return False
        return (self.get_clock().now().nanoseconds / 1e9 - stamp) <= MAX_JS_AGE_S

    def jog_cartesian(self, axis, delta_m):
        if not self.joints_fresh():
            return None
        xyz, rpy = self.get_current_tcp()
        base = list(xyz) + list(rpy)
        idx = {'x': 0, 'y': 1, 'z': 2}[axis]
        base[idx] += delta_m
        self.send_cartesian_pose(*base)
        return base

    def send_joint_angles_deg(self, deg_list):
        q_rad = [math.radians(float(d)) for d in deg_list]
        msg = Float64MultiArray()
        msg.data = q_rad
        self.joint_pub.publish(msg)
        with self._lock:
            self._last_target_wcs = None
            off = self._tool_offset_x
        return forward_kinematics_tcp(q_rad, off)

    def jog_joint_deg(self, joint_idx, delta_deg):
        if not self.joints_fresh():
            return None
        with self._lock:
            deg_list = [math.degrees(q) for q in self._actual_joints]
        deg_list[joint_idx] += delta_deg
        self.send_joint_angles_deg(deg_list)
        return deg_list

    def enable_axis(self, state):
        m = Float64MultiArray(); m.data = [1.0 if state else 0.0]; self.enable_pub.publish(m)

    def set_estop(self, active):
        m = Float64MultiArray(); m.data = [1.0 if active else 0.0]; self.estop_pub.publish(m)

    def set_suction(self, active: bool):
        msg = Bool()
        msg.data = bool(active)
        self.suction_pub.publish(msg)

    def unlock_and_enable_sequence(self):
        def _worker():
            self.set_estop(False); self.enable_axis(False); time.sleep(0.08)
            r1 = Float64MultiArray(); r1.data = [1.0]; self.reset_pub.publish(r1); time.sleep(0.20)
            r0 = Float64MultiArray(); r0.data = [0.0]; self.reset_pub.publish(r0); time.sleep(0.08)
            self.enable_axis(True)
        threading.Thread(target=_worker, daemon=True).start()


class Gui:
    def __init__(self, root, node):
        self.root = root
        self.node = node
        self.calib_points = self._load_calib()
        root.title("WCS Control & Calibration — robot_supervised_control (v7)")
        root.geometry("1040x920")

        # 1. Supervisory Status Bar
        status = ttk.LabelFrame(root, text="Supervisory Status (PLC + ROS 2)", padding=6)
        status.pack(fill=tk.X, padx=10, pady=4)
        self.comm_label = ttk.Label(status, text="Comm: ?", font=('Courier', 10, 'bold'))
        self.comm_label.pack(side=tk.LEFT, padx=10)
        self.plc_label = ttk.Label(status, text="PLC State: ?", font=('Courier', 10, 'bold'))
        self.plc_label.pack(side=tk.LEFT, padx=10)
        self.axis_label = ttk.Label(status, text="Axis Enable: ?", font=('Courier', 10, 'bold'))
        self.axis_label.pack(side=tk.LEFT, padx=10)
        self.age_label = ttk.Label(status, text="JS Age: ?", font=('Courier', 9))
        self.age_label.pack(side=tk.LEFT, padx=10)

        # 2. Live Tool WCS Readout
        tw = ttk.LabelFrame(root, text="Live Tool Center Point (WCS in base_link)", padding=8)
        tw.pack(fill=tk.X, padx=10, pady=4)
        self.tool_label = ttk.Label(
            tw,
            text="X: ---.--- m   Y: ---.--- m   Z: ---.--- m  |  R: --.-°  P: --.-°  Y: --.-°",
            font=('Courier', 11, 'bold'), foreground='#0055aa')
        self.tool_label.pack(side=tk.LEFT, padx=6)
        ttk.Button(tw, text="Sync Target to Current", command=self.sync_entries_to_current
                   ).pack(side=tk.RIGHT, padx=6)

        # 3. Absolute Cartesian Target (OPW IK + Ruckig)
        wcs_f = ttk.LabelFrame(root, text="Cartesian Target Pose (meters & degrees)", padding=8)
        wcs_f.pack(fill=tk.X, padx=10, pady=4)
        self.entries = {}
        defaults = [("X (m):", "1.800"), ("Y (m):", "0.350"), ("Z (m):", "1.650"),
                    ("Roll (°):", "0.0"), ("Pitch (°):", "90.0"), ("Yaw (°):", "0.0")]
        for col, (lbl, val) in enumerate(defaults):
            ttk.Label(wcs_f, text=lbl).grid(row=0, column=col * 2, padx=3, pady=3)
            e = ttk.Entry(wcs_f, width=8)
            e.insert(0, val)
            e.grid(row=0, column=col * 2 + 1, padx=3, pady=3)
            self.entries[lbl] = e
        ttk.Button(wcs_f, text="Send Pose (Ruckig)", command=self.send_pose
                   ).grid(row=0, column=12, padx=12)

        # 4. Cartesian Jogging
        jog_f = ttk.LabelFrame(root, text="Cartesian Jogging (Orientation Locked)", padding=8)
        jog_f.pack(fill=tk.X, padx=10, pady=4)
        step_box = ttk.Frame(jog_f)
        step_box.pack(side=tk.LEFT, padx=12)
        ttk.Label(step_box, text="Step (cm):").pack(side=tk.LEFT)
        self.jog_step_var = tk.StringVar(value="2.0")
        ttk.Combobox(step_box, textvariable=self.jog_step_var,
                     values=["0.5", "1.0", "2.0", "5.0", "10.0"], width=6).pack(side=tk.LEFT, padx=5)

        jg = ttk.Frame(jog_f)
        jg.pack(side=tk.LEFT, padx=20)
        ttk.Button(jg, text="↑ +Z", width=11, command=lambda: self.do_jog('z', +1)).grid(row=0, column=1, padx=3, pady=2)
        ttk.Button(jg, text="← -Y", width=11, command=lambda: self.do_jog('y', -1)).grid(row=1, column=0, padx=3, pady=2)
        ttk.Button(jg, text="→ +X (Fwd)", width=11, command=lambda: self.do_jog('x', +1)).grid(row=1, column=1, padx=3, pady=2)
        ttk.Button(jg, text="→ +Y", width=11, command=lambda: self.do_jog('y', +1)).grid(row=1, column=2, padx=3, pady=2)
        ttk.Button(jg, text="↓ -Z", width=11, command=lambda: self.do_jog('z', -1)).grid(row=2, column=1, padx=3, pady=2)
        ttk.Button(jg, text="← -X (Back)", width=11, command=lambda: self.do_jog('x', -1)).grid(row=2, column=0, padx=3, pady=2)

        # 5. Calibration & Teach Points
        cal_f = ttk.LabelFrame(root, text="TCP Calibration & Saved Waypoints", padding=8)
        cal_f.pack(fill=tk.X, padx=10, pady=4)
        ttk.Label(cal_f, text="Tool X Offset (m):").pack(side=tk.LEFT, padx=4)
        self.tool_off_entry = ttk.Entry(cal_f, width=8)
        self.tool_off_entry.insert(0, "0.195")
        self.tool_off_entry.pack(side=tk.LEFT, padx=4)
        ttk.Button(cal_f, text="Apply Offset", command=self.apply_tool_offset).pack(side=tk.LEFT, padx=6)

        ttk.Label(cal_f, text=" |  Point Name:").pack(side=tk.LEFT, padx=4)
        self.pt_name_var = tk.StringVar(value="Home")
        self.pt_combo = ttk.Combobox(cal_f, textvariable=self.pt_name_var,
                                     values=list(self.calib_points.keys()), width=14)
        self.pt_combo.pack(side=tk.LEFT, padx=4)
        ttk.Button(cal_f, text="Teach Current", command=self.teach_point).pack(side=tk.LEFT, padx=4)
        ttk.Button(cal_f, text="Go To Point", command=self.goto_point).pack(side=tk.LEFT, padx=4)

        # 6. Joint Space Control, Joint Jogging & Telemetry
        jf = ttk.LabelFrame(root, text="Joint Space Control & Jogging (degrees -> Ruckig S-Curve)", padding=8)
        jf.pack(fill=tk.X, padx=10, pady=4)

        j_top = ttk.Frame(jf)
        j_top.pack(fill=tk.X, pady=2)
        ttk.Label(j_top, text="Joint Jog Step (°):").pack(side=tk.LEFT, padx=4)
        self.joint_jog_var = tk.StringVar(value="5.0")
        ttk.Combobox(j_top, textvariable=self.joint_jog_var,
                     values=("1.0", "2.0", "5.0", "10.0", "15.0"), width=6).pack(side=tk.LEFT, padx=4)
        ttk.Button(j_top, text="Load Current Angles", command=self.load_current_joints).pack(side=tk.LEFT, padx=10)
        ttk.Button(j_top, text="Zero All (0°)", command=self.zero_all_joints).pack(side=tk.LEFT, padx=4)
        ttk.Button(j_top, text="Send Joints (Ruckig)", command=self.send_joints_cmd).pack(side=tk.RIGHT, padx=6)

        j_grid = ttk.Frame(jf)
        j_grid.pack(fill=tk.X, pady=4)
        self.joint_entries = []
        self.joint_labels = []
        for i, jn in enumerate(JOINT_NAMES):
            col_frame = ttk.Frame(j_grid)
            col_frame.pack(side=tk.LEFT, expand=True, padx=4)
            ttk.Label(col_frame, text=jn, font=('Courier', 9, 'bold')).pack()
            e = ttk.Entry(col_frame, width=8, justify='center')
            e.insert(0, "0.0")
            e.pack(pady=2)
            self.joint_entries.append(e)

            jog_row = ttk.Frame(col_frame)
            jog_row.pack()
            ttk.Button(jog_row, text="-", width=3, command=lambda idx=i: self.do_joint_jog(idx, -1)).pack(side=tk.LEFT, padx=1)
            ttk.Button(jog_row, text="+", width=3, command=lambda idx=i: self.do_joint_jog(idx, +1)).pack(side=tk.LEFT, padx=1)

            lbl = ttk.Label(col_frame, text="Act: ---.--°", font=('Courier', 9))
            lbl.pack(pady=2)
            self.joint_labels.append(lbl)

        # 7. Suction Gripper Control
        gf = ttk.LabelFrame(root, text="Suction Gripper Control", padding=8)
        gf.pack(fill=tk.X, padx=10, pady=4)
        ttk.Button(gf, text="Suction ON (Close / Grip)",
                   command=lambda: self.toggle_suction(True)).pack(side=tk.LEFT, padx=6)
        ttk.Button(gf, text="Suction OFF (Open / Release)",
                   command=lambda: self.toggle_suction(False)).pack(side=tk.LEFT, padx=6)
        self.suction_status_lbl = ttk.Label(gf, text="State: OFF", font=('Courier', 10, 'bold'), foreground='gray')
        self.suction_status_lbl.pack(side=tk.LEFT, padx=15)

        # 8. Safety & PLC Interlock Controls
        sf = ttk.LabelFrame(root, text="Safety & PLC Interlocks (Rule R-12)", padding=8)
        sf.pack(fill=tk.X, padx=10, pady=4)
        ttk.Button(sf, text="Reset & Unlock PLC (R-12)",
                   command=self.unlock_plc).pack(side=tk.LEFT, padx=6)
        ttk.Button(sf, text="Disable Axis",
                   command=lambda: self.node.enable_axis(False)).pack(side=tk.LEFT, padx=6)
        tk.Button(sf, text="LATCHED E-STOP!", command=self.trigger_estop,
                  bg='#cc0000', fg='white', font=('Courier', 12, 'bold')
                  ).pack(side=tk.LEFT, padx=20, fill=tk.X, expand=True)

        # 9. Log
        lf = ttk.LabelFrame(root, text="Event Log", padding=6)
        lf.pack(fill=tk.BOTH, expand=True, padx=10, pady=4)
        self.log_text = tk.Text(lf, height=10, font=('Courier', 9))
        self.log_text.pack(fill=tk.BOTH, expand=True)

        self.log("WCS Control & Calibration GUI v7 ready.")
        self.log("Click 'Reset & Unlock PLC (R-12)' to transition PLC to RUNNING.")
        self.root.after(GUI_REFRESH_MS, self.refresh)

    def _load_calib(self):
        if os.path.exists(CALIB_FILE):
            try:
                with open(CALIB_FILE, "r") as f:
                    return json.load(f)
            except Exception:
                pass
        return {
            "Home": [1.85, 0.0, 1.85, 0.0, 90.0, 0.0],
            "Pick_Right": [1.50, -0.75, 1.10, 0.0, 90.0, 0.0],
            "Place_Left": [1.60, 0.80, 1.95, 0.0, 90.0, 0.0],
        }

    def _save_calib(self):
        os.makedirs(os.path.dirname(CALIB_FILE), exist_ok=True)
        with open(CALIB_FILE, "w") as f:
            json.dump(self.calib_points, f, indent=2)

    def log(self, msg):
        self.log_text.insert(tk.END, msg + "\n")
        self.log_text.see(tk.END)

    def sync_entries_to_current(self):
        xyz, rpy = self.node.get_current_tcp()
        vals = [f"{xyz[0]:.3f}", f"{xyz[1]:.3f}", f"{xyz[2]:.3f}",
                f"{rpy[0]:.1f}", f"{rpy[1]:.1f}", f"{rpy[2]:.1f}"]
        for k, v in zip(self.entries.keys(), vals):
            self.entries[k].delete(0, tk.END)
            self.entries[k].insert(0, v)
        with self.node._lock:
            self.node._last_target_wcs = xyz + rpy
        self.log("Synced target entries to current TCP WCS.")

    def send_pose(self):
        try:
            vals = [float(self.entries[k].get()) for k in self.entries]
        except ValueError:
            self.log("ERR: Invalid numeric input."); return
        self.node.send_cartesian_pose(*vals)
        self.log(f"SENT WCS -> X={vals[0]:.3f}, Y={vals[1]:.3f}, Z={vals[2]:.3f} | RPY=({vals[3]:.1f}, {vals[4]:.1f}, {vals[5]:.1f})")

    def do_jog(self, axis, direction):
        try:
            step_m = (float(self.jog_step_var.get()) / 100.0) * direction
        except ValueError:
            step_m = DEFAULT_JOG_STEP_M * direction
        res = self.node.jog_cartesian(axis, step_m)
        if res is None:
            self.log("ERR: no fresh /joint_states - jog refused.")
            return
        self.log(f"JOG {axis.upper()} ({step_m*100:+.1f} cm) -> ({res[0]:.3f}, {res[1]:.3f}, {res[2]:.3f})")

    def apply_tool_offset(self):
        try:
            val = float(self.tool_off_entry.get())
        except ValueError:
            self.log("ERR: Invalid tool offset."); return
        with self.node._lock:
            self.node._tool_offset_x = val
        self.log(f"Applied Tool X Offset = {val:.4f} m for FK readout.")

    def teach_point(self):
        name = self.pt_name_var.get().strip()
        if not name:
            return
        xyz, rpy = self.node.get_current_tcp()
        pt = [round(xyz[0], 4), round(xyz[1], 4), round(xyz[2], 4),
              round(rpy[0], 2), round(rpy[1], 2), round(rpy[2], 2)]
        self.calib_points[name] = pt
        self._save_calib()
        self.pt_combo['values'] = list(self.calib_points.keys())
        self.log(f"TAUGHT '{name}': {pt}")

    def goto_point(self):
        name = self.pt_name_var.get().strip()
        if name not in self.calib_points:
            self.log(f"ERR: Unknown waypoint '{name}'"); return
        pt = self.calib_points[name]
        for k, v in zip(self.entries.keys(), pt):
            self.entries[k].delete(0, tk.END)
            self.entries[k].insert(0, str(v))
        self.node.send_cartesian_pose(*pt)
        self.log(f"GOTO '{name}' -> {pt}")

    def load_current_joints(self):
        with self.node._lock:
            degs = [math.degrees(q) for q in self.node._actual_joints]
        for e, d in zip(self.joint_entries, degs):
            e.delete(0, tk.END)
            e.insert(0, f"{d:.2f}")
        self.log("Loaded current joint angles (deg).")

    def zero_all_joints(self):
        for e in self.joint_entries:
            e.delete(0, tk.END)
            e.insert(0, "0.0")
        self.send_joints_cmd()

    def send_joints_cmd(self):
        try:
            degs = [float(e.get()) for e in self.joint_entries]
        except ValueError:
            self.log("ERR: Invalid joint angle input.")
            return
        xyz, rpy = self.node.send_joint_angles_deg(degs)
        self.log(f"SENT JOINTS {[round(d, 1) for d in degs]} -> TCP ({xyz[0]:.3f}, {xyz[1]:.3f}, {xyz[2]:.3f})")

    def do_joint_jog(self, idx, direction):
        try:
            step_deg = float(self.joint_jog_var.get()) * direction
        except ValueError:
            step_deg = 5.0 * direction
        new_degs = self.node.jog_joint_deg(idx, step_deg)
        if new_degs is None:
            self.log("ERR: no fresh /joint_states - jog refused.")
            return
        self.joint_entries[idx].delete(0, tk.END)
        self.joint_entries[idx].insert(0, f"{new_degs[idx]:.2f}")
        self.log(f"JOG {JOINT_NAMES[idx]} ({step_deg:+.1f}°) -> {new_degs[idx]:.2f}°")

    def toggle_suction(self, state: bool):
        self.node.set_suction(state)
        self.suction_status_lbl.config(
            text=f"State: {'ON' if state else 'OFF'}",
            foreground='green' if state else 'gray'
        )
        self.log(f"GRIPPER -> Suction {'ON (Close)' if state else 'OFF (Open)'}")

    def unlock_plc(self):
        self.node.unlock_and_enable_sequence()
        self.log("Executed 4-step PLC Reset & Axis Enable sequence (Rule R-12).")

    def trigger_estop(self):
        self.node.set_estop(True)
        self.log("EMERGENCY STOP LATCHED!")

    def refresh(self):
        with self.node._lock:
            comm = self.node._comm_ok
            st = self.node._plc_state
            en = self.node._axis_enabled
            stamp = self.node._actual_stamp
            joints = tuple(self.node._actual_joints)

        self.comm_label.config(text=f"Comm: {'OK' if comm else 'DOWN'}",
                               foreground='green' if comm else 'red')
        st_name = PLC_STATE_NAMES.get(st, f"UNKNOWN({st})")
        self.plc_label.config(text=f"PLC: {st_name}",
                              foreground='green' if st in (4, 5) else ('red' if st in (6, 7, 8) else 'orange'))
        self.axis_label.config(text=f"Enable: {'ON' if en else 'OFF'}",
                               foreground='green' if en else 'gray')
        now = self.node.get_clock().now().nanoseconds / 1e9
        age = (now - stamp) if stamp > 0 else -1.0
        self.age_label.config(text=f"JS Age: {age:.2f}s")

        for jn, val, lbl in zip(JOINT_NAMES, joints, self.joint_labels):
            lbl.config(text=f"Act: {math.degrees(val):6.2f}°")

        (x, y, z), (r, p, yw) = self.node.get_current_tcp()
        self.tool_label.config(
            text=f"X: {x:6.3f} m   Y: {y:6.3f} m   Z: {z:6.3f} m  |  "
                 f"R: {r:5.1f}°  P: {p:5.1f}°  Y: {yw:5.1f}°")

        self.root.after(GUI_REFRESH_MS, self.refresh)


def main():
    root = tk.Tk()
    rclpy.init()
    node = WcsGuiNode()
    Gui(root, node)
    def _spin():
        try:
            rclpy.spin(node)
        except Exception:
            pass

    threading.Thread(target=_spin, daemon=True).start()
    try:
        root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
