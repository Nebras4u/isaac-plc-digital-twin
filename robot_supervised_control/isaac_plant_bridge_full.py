import builtins
import os
os.environ["ROS_DOMAIN_ID"] = "42"
import struct
import time
import threading
import zlib
import yaml
import numpy as np
import socket, carb.settings
_s = carb.settings.get_settings()
_s.set("/app/runLoops/main/rateLimitEnabled", False)
_s.set("/app/runLoops/main/rateLimitFrequency", 60)
_s.set("/app/runLoops/present/rateLimitFrequency", 60)
_s.set("/persistent/simulation/minFrameRate", 30)
_s.set("/rtx/post/dlss/execMode", 3)  # 0 = Performance, 3 = Ultra Performance
_s.set("/rtx/directLighting/sampledLighting/enabled", False)
_s.set("/rtx/reflections/enabled", False)
_s.set("/rtx/ambientOcclusion/enabled", False)
_s.set("/rtx/shadows/enabled", False)           # إطفاء الظلال الثقيلة
_s.set("/rtx/translucency/enabled", False)      # إطفاء حسابات الشفافية الثقيلة للوح الزجاجي

# ── 0. Cleanup previous run (Script Editor hot-reload guard, fix #4) ──
for _attr in ("_active_physx_sub", "_active_timeline_sub",
              "_active_plant_bridge", "_active_suction_mgr"):
    _old = getattr(builtins, _attr, None)
    if _old is not None:
        try:
            if _attr == "_active_plant_bridge":
                _old.stop()
            elif _attr == "_active_suction_mgr":
                _old.shutdown()
            else:
                _old.unsubscribe()
        except Exception as _e:
            print(f"[IsaacPlant] cleanup {_attr} failed: {_e}")
        setattr(builtins, _attr, None)
print("[IsaacPlant] Previous run cleaned up (if any).")

# ── 1. Modbus TCP Client ────────────────────────────────────────────
class SimpleModbusTCP:
    def __init__(self, host: str, port: int, timeout: float = 0.12):
        self.host = host
        self.port = port
        self.timeout = timeout
        self.sock = None
        self.tid = 0

    def connect(self):
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
        s.settimeout(self.timeout)
        s.connect((self.host, self.port))
        self.sock = s

    def close(self):
        if self.sock is not None:
            try: self.sock.close()
            except Exception: pass
            self.sock = None

    def _recv_exact(self, n: int) -> bytes:
        buf = bytearray()
        while len(buf) < n:
            chunk = self.sock.recv(n - len(buf))
            if not chunk: raise ConnectionError("Modbus TCP connection closed")
            buf.extend(chunk)
        return bytes(buf)

    def read_input_registers_bytes(self, start_addr: int, count: int) -> bytes:
        self.tid = (self.tid + 1) & 0xFFFF
        req = struct.pack(">HHHBBHH", self.tid, 0, 6, 1, 4, start_addr, count)
        self.sock.sendall(req)
        hdr = self._recv_exact(7)
        _, _, length, _ = struct.unpack(">HHHB", hdr)
        pdu = self._recv_exact(length - 1)
        if pdu[0] != 4 or len(pdu) < 2 + count * 2:
            raise IOError("Modbus read error")
        return pdu[2:2 + count * 2]

    def write_multiple_registers_bytes(self, start_addr: int, raw_bytes: bytes):
        count = len(raw_bytes) // 2
        byte_count = count * 2
        self.tid = (self.tid + 1) & 0xFFFF
        pdu_hdr = struct.pack(">BBHHB", 1, 16, start_addr, count, byte_count)
        mbap = struct.pack(">HHH", self.tid, 0, len(pdu_hdr) + byte_count)
        self.sock.sendall(mbap + pdu_hdr + raw_bytes[:byte_count])
        hdr = self._recv_exact(7)
        _, _, length, _ = struct.unpack(">HHHB", hdr)
        pdu = self._recv_exact(length - 1)
        if pdu[0] != 16: raise IOError("Modbus write error")

# ── 2. Isaac Sim Imports ────────────────────────────────────────────
import omni.usd, omni.physx, omni.timeline
import omni.physics.tensors as tensors
from pxr import UsdPhysics, UsdGeom, Sdf, Gf, Usd

try: from pxr import PhysxSchema
except ImportError: PhysxSchema = None

try: from isaacsim.core.prims import RigidPrim
except ImportError:
    try: from omni.isaac.core.prims import RigidPrim
    except ImportError: RigidPrim = None

JOINT_SENSOR_AVAILABLE = False
try:
    from isaacsim.sensors.experimental.physics import JointStateSensor
    JOINT_SENSOR_AVAILABLE = True
    print("[IsaacPlant] JointStateSensor available (fast path).")
except Exception as e:
    print(f"[IsaacPlant] JointStateSensor not available ({e}); using ArticulationView fallback.")

# ── 3. Configuration ────────────────────────────────────────────────
ROBOT_CFG_PATH = "/workspace/robot.yaml"
PLC_IP = "127.0.0.1"
PLC_PORT = 5020
DB_FROM_PLC = 37
DB_TO_PLC = 39
NUM_JOINTS = 6
PLC_HB_TIMEOUT_S = 0.15
TX_RATE_HZ = 50.0
PERF_LOG = False

BLOCKING_PLC_STATES = frozenset({6, 7, 8})
MAX_VEL_DEG_S = np.array([115.0, 115.0, 120.0, 179.0, 172.0, 219.0], dtype=np.float64)
PHYSICS_STALE_S = 0.120
ROBOT_PRIM_PATH = None

SUCTION_CHECK_PERIOD_S = 0.1
RIGID_RETRY_S = 1.0
TRACK_TIMES = (0.0, 0.1, 0.25, 0.5, 1.0, 2.0)
SUCTION_JOINT_PREFIX = "SuctionJoint"
SUCTION_JOINT_ROOT = "/World"
DETACH_SETTLE_S = 0.15

DEG2RAD = np.pi / 180.0
RAD2DEG = 180.0 / np.pi

def load_robot_cfg(path: str) -> dict:
    try:
        with open(path, "r") as f: loaded = yaml.safe_load(f)
        if loaded and "robot" in loaded: return loaded["robot"]
    except Exception as e:
        print(f"[IsaacPlant] Warning: could not load {path}: {e}")
    return {}

# ── 4. SuctionManager ───────────────────────────────────────────────
class SuctionManager:
    def __init__(self, cfg: dict):
        suction_cfg = cfg.get("suction", {}) or {}
        self._suction_enabled = bool(suction_cfg.get("enabled", True))
        robot_scope = cfg.get("isaac_scope", "/World/kr6")
        self._min_engaged_cups = int(suction_cfg.get("min_engaged_cups", 3))
        self._contact_tol_m = float(suction_cfg.get("contact_tol_m", 0.004))
        self._max_pen_m = float(suction_cfg.get("max_penetration_m", 0.06))
        self._plate_iters = int(suction_cfg.get("plate_solver_iters", 32))
        self._snap_to_face = bool(suction_cfg.get("snap_to_face", False))
        self._auto_tips = bool(suction_cfg.get("auto_cup_tips", True))
        self._filter_collision = bool(suction_cfg.get("filter_plate_gripper_collision", False))
        self._contact_tol_u = self._contact_tol_m
        self._max_pen_u = self._max_pen_m
        self._last_diag_t = 0.0
        self._cup_pts = []
        self._ee_at_on = None
        self._mpu = 1.0
        self._track = None
        self._plate_at_on = {}
        self._rigid_prim_cache = {}
        self._rigid_fail_t = {}
        self._joint_paths = []
        self._suction_on = False
        self._attached_payload_path = None
        self._last_suction_check_t = 0.0
        self._last_logged_count = {}
        self.detach_settle_until = 0.0

        ee_tpl = suction_cfg.get("ee_prim", "{scope}/link_6")
        self._ee_prim_path = ee_tpl.replace("{scope}", robot_scope)
        self._payload_candidates = list(suction_cfg.get("payload_candidates", []))
        self._cups_local = [Gf.Vec3d(*c) for c in suction_cfg.get("cups_local", [])]

        if self._suction_enabled:
            stage = omni.usd.get_context().get_stage()
            mpu = UsdGeom.GetStageMetersPerUnit(stage) or 1.0
            self._mpu = mpu
            self._cup_pts = [np.array([[c[0], c[1], c[2]]]) for c in self._cups_local]
            if self._auto_tips:
                pts = self._collect_cup_points(stage)
                if pts is not None: self._cup_pts = pts
            if self._filter_collision:
                for pth in self._payload_candidates:
                    pprim = stage.GetPrimAtPath(pth)
                    if pprim.IsValid():
                        fp = UsdPhysics.FilteredPairsAPI.Apply(pprim)
                        fp.CreateFilteredPairsRel().AddTarget(Sdf.Path(self._ee_prim_path))
                        print(f"[suction] collision filtered: {pth} <-> {self._ee_prim_path}")
            self._contact_tol_u = self._contact_tol_m / mpu
            self._max_pen_u = self._max_pen_m / mpu
            self._remove_suction_joints(stage)
            for p in self._payload_candidates:
                prim = stage.GetPrimAtPath(p)
                if prim.IsValid():
                    rb = UsdPhysics.RigidBodyAPI(prim)
                    if rb:
                        rb.CreateKinematicEnabledAttr().Set(False)
                        print(f"[suction] Cleaned up {p} on startup.")

        print(f"[suction] Ready. enabled={self._suction_enabled} ee={self._ee_prim_path} "
              f"cups={len(self._cups_local)} min_cups={self._min_engaged_cups} "
              f"gap_tol={self._contact_tol_m}m max_pen={self._max_pen_m}m "
              f"candidates={self._payload_candidates}")

    def set_suction_state(self, state: bool):
        if not self._suction_enabled: return
        new_state = bool(state)
        if new_state == self._suction_on: return
        self._suction_on = new_state
        if new_state:
            print("[suction] SUCTION ON")
            self._last_logged_count.clear()
            self._record_plate_positions()
        else:
            print("[suction] SUCTION OFF")
            self._detach_payload()

    def on_suction_cmd(self, msg):
        self.set_suction_state(bool(msg.data))

    def _get_rigid_prim(self, path):
        if RigidPrim is None: return None
        rp = self._rigid_prim_cache.get(path)
        if rp is not None: return rp
        t_fail = self._rigid_fail_t.get(path)
        if t_fail is not None and (time.monotonic() - t_fail) < RIGID_RETRY_S: return None
        try:
            rp = RigidPrim(prim_paths_expr=path)
            rp.initialize()
            self._rigid_prim_cache[path] = rp
            self._rigid_fail_t.pop(path, None)
            return rp
        except Exception:
            self._rigid_fail_t[path] = time.monotonic()
            return None

    def _get_prim_world_transform(self, prim_path):
        try:
            stage = omni.usd.get_context().get_stage()
            prim = stage.GetPrimAtPath(prim_path)
            if not prim.IsValid(): return None
            usd_m = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
            rp = self._get_rigid_prim(prim_path)
            if rp is None: return usd_m
            try:
                pos, quat = rp.get_world_poses()
                p, q = pos[0], quat[0]
                sc = [usd_m.GetRow3(k).GetLength() for k in range(3)]
                S = Gf.Matrix4d(1.0); S.SetScale(Gf.Vec3d(*sc))
                R = Gf.Matrix4d(1.0)
                R.SetRotate(Gf.Quatd(float(q[0]), Gf.Vec3d(float(q[1]), float(q[2]), float(q[3]))))
                T = Gf.Matrix4d(1.0)
                T.SetTranslate(Gf.Vec3d(float(p[0]), float(p[1]), float(p[2])))
                return S * R * T
            except Exception:
                return usd_m
        except Exception:
            return None

    def _remove_suction_joints(self, stage):
        root = stage.GetPrimAtPath(SUCTION_JOINT_ROOT)
        if root.IsValid():
            for child in list(root.GetChildren()):
                if child.GetName().startswith(SUCTION_JOINT_PREFIX):
                    stage.RemovePrim(child.GetPath())
        self._joint_paths = []

    def _plate_geometry(self, payload_path):
        plate_w = self._get_prim_world_transform(payload_path)
        if plate_w is None: return None
        stage = omni.usd.get_context().get_stage()
        prim = stage.GetPrimAtPath(payload_path)
        if not prim.IsValid(): return None
        cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
        rng = cache.ComputeUntransformedBound(prim).ComputeAlignedRange()
        if rng.IsEmpty(): return None
        lo, hi = rng.GetMin(), rng.GetMax()
        scale = [plate_w.GetRow3(k).GetLength() for k in range(3)]
        half = [(hi[k] - lo[k]) * 0.5 for k in range(3)]
        center = [(hi[k] + lo[k]) * 0.5 for k in range(3)]
        k_thin = int(np.argmin([half[k] * scale[k] for k in range(3)]))
        return {"plate_w": plate_w, "lo": lo, "hi": hi, "scale": scale,
                "half": half, "center": center, "k": k_thin}

    def _collect_cup_points(self, stage):
        try:
            ee_prim = stage.GetPrimAtPath(self._ee_prim_path)
            if not ee_prim.IsValid() or not self._cups_local: return None
            tc = Usd.TimeCode.Default()
            ee_inv = UsdGeom.Xformable(ee_prim).ComputeLocalToWorldTransform(tc).GetInverse()
            cup_prims = []
            for pr in Usd.PrimRange(ee_prim, Usd.TraverseInstanceProxies()):
                if pr.GetName().startswith("Suction_Cup"): cup_prims.append(pr)
            cup_prims.sort(key=lambda x: x.GetName())
            if len(cup_prims) != len(self._cups_local):
                print(f"[suction] found {len(cup_prims)} Suction_Cup prims, "
                      f"yaml has {len(self._cups_local)}; using yaml points")
                return None
            out = []
            for pr in cup_prims:
                chunks = []
                for m in Usd.PrimRange(pr, Usd.TraverseInstanceProxies()):
                    if not m.IsA(UsdGeom.Mesh): continue
                    pts = UsdGeom.Mesh(m).GetPointsAttr().Get()
                    if pts is None or len(pts) == 0: continue
                    P = np.array(pts, dtype=np.float64).reshape(-1, 3)
                    M = UsdGeom.Xformable(m).ComputeLocalToWorldTransform(tc) * ee_inv
                    Mn = np.array([[M[r][c] for c in range(4)] for r in range(4)])
                    chunks.append(P @ Mn[:3, :3] + Mn[3, :3])
                if not chunks:
                    print(f"[suction] no mesh points under {pr.GetPath()}; using yaml points")
                    return None
                Q = np.vstack(chunks)
                if len(Q) > 20000: Q = Q[::len(Q) // 20000 + 1]
                out.append(Q)
            allp = np.vstack(out)
            lo_, hi_ = allp.min(axis=0), allp.max(axis=0)
            Y = np.array([[c[0], c[1], c[2]] for c in self._cups_local])
            print(f"[suction] cup meshes: {len(out)} cups, {len(allp)} pts | link_6 extent "
                  f"x[{lo_[0]:.3f},{hi_[0]:.3f}] y[{lo_[1]:.3f},{hi_[1]:.3f}] z[{lo_[2]:.3f},{hi_[2]:.3f}] "
                  f"| yaml cup pts x[{Y[:,0].min():.3f},{Y[:,0].max():.3f}]")
            return out
        except Exception as e:
            print(f"[suction] cup mesh collection failed ({e}); using yaml points")
            return None

    def _cup_contacts(self, payload_path):
        g = self._plate_geometry(payload_path)
        ee_w = self._get_prim_world_transform(self._ee_prim_path)
        if g is None or ee_w is None or not self._cup_pts: return []
        M = ee_w * g["plate_w"].GetInverse()
        Mn = np.array([[M[r][c] for c in range(4)] for r in range(4)])
        R, T = Mn[:3, :3], Mn[3, :3]
        k, sc = g["k"], g["scale"]
        center, half, lo, hi = g["center"], g["half"], g["lo"], g["hi"]
        tol_u = self._contact_tol_u
        rim_band = 0.005 / self._mpu
        loc = [pts @ R + T for pts in self._cup_pts]
        side = float(np.mean([L[:, k].mean() for L in loc])) - center[k]
        s = 1.0 if side >= 0.0 else -1.0
        out = []
        for i, L in enumerate(loc):
            hv = (s * (L[:, k] - center[k]) - half[k]) * sc[k]
            h = float(hv.min())
            rim = hv <= h + rim_band
            q = L[rim].mean(axis=0)
            ok = True
            for a in range(3):
                if a == k: continue
                t = tol_u / sc[a] if sc[a] > 1e-9 else tol_u
                if not (lo[a] - t <= q[a] <= hi[a] + t):
                    ok = False; break
            if not ok: continue
            rl = self._cup_pts[i][rim].mean(axis=0)
            rim_local = Gf.Vec3d(float(rl[0]), float(rl[1]), float(rl[2]))
            out.append((i, ee_w.Transform(rim_local), h, rim_local))
        return out

    def _motion_str(self, payload_path):
        try:
            k = self._mpu * 1000.0
            pl = self._get_prim_world_transform(payload_path)
            ee = self._get_prim_world_transform(self._ee_prim_path)
            t_pl = self._plate_at_on.get(payload_path)
            if pl is None or ee is None or t_pl is None or self._ee_at_on is None: return ""
            dp = (pl.ExtractTranslation() - t_pl) * k
            de = (ee.ExtractTranslation() - self._ee_at_on) * k
            return (f" | since ON (mm): plate=({dp[0]:.0f},{dp[1]:.0f},{dp[2]:.0f}) "
                    f"gripper=({de[0]:.0f},{de[1]:.0f},{de[2]:.0f})")
        except Exception:
            return ""

    def step(self):
        if not self._suction_enabled or not self._suction_on: return
        if self._attached_payload_path is not None:
            self._track_step(); return
        now = time.monotonic()
        if (now - self._last_suction_check_t) < SUCTION_CHECK_PERIOD_S: return
        self._last_suction_check_t = now
        total = len(self._cups_local)
        for payload_path in self._payload_candidates:
            contacts = self._cup_contacts(payload_path)
            engaged = [c for c in contacts if -self._max_pen_u <= c[2] <= self._contact_tol_u]
            if contacts and (now - self._last_diag_t) >= 0.5:
                self._last_diag_t = now
                hs = [c[2] * self._mpu * 1000.0 for c in contacts]
                print(f"[suction-diag] {payload_path}: {len(contacts)} cups over plate, "
                      f"h(mm) min/mean/max = {min(hs):.1f}/{sum(hs)/len(hs):.1f}/{max(hs):.1f} "
                      f"(+ gap, - penetration)" + self._motion_str(payload_path))
            if self._last_logged_count.get(payload_path) != len(engaged):
                self._last_logged_count[payload_path] = len(engaged)
                print(f"[suction] {payload_path}: {len(engaged)}/{total} cups on plate "
                      f"| need {self._min_engaged_cups}")
            if len(engaged) >= self._min_engaged_cups:
                self._attach_payload(payload_path, engaged); return

    def _attach_payload(self, payload_path, engaged):
        try:
            stage = omni.usd.get_context().get_stage()
            self._remove_suction_joints(stage)
            ee_w = self._get_prim_world_transform(self._ee_prim_path)
            g = self._plate_geometry(payload_path)
            if ee_w is None or g is None: return
            plate_w = g["plate_w"]; k = g["k"]
            rp = self._get_rigid_prim(payload_path)
            if rp:
                rp.set_linear_velocities(np.zeros((1, 3), dtype=np.float32))
                rp.set_angular_velocities(np.zeros((1, 3), dtype=np.float32))
            if PhysxSchema is not None:
                try:
                    api = PhysxSchema.PhysxRigidBodyAPI.Apply(stage.GetPrimAtPath(payload_path))
                    api.CreateSolverPositionIterationCountAttr().Set(self._plate_iters)
                    api.CreateSolverVelocityIterationCountAttr().Set(4)
                except Exception:
                    pass
            n = len(engaged)
            c_local = Gf.Vec3d(0.0, 0.0, 0.0)
            for c in engaged: c_local += c[3]
            c_local = c_local / n
            c_world = ee_w.Transform(c_local)
            mean_h = sum(c[2] for c in engaged) / n
            q = (ee_w.RemoveScaleShear() * plate_w.RemoveScaleShear().GetInverse()).ExtractRotationQuat()
            qi = q.GetImaginary()
            qr = Gf.Quatf(float(q.GetReal()), float(qi[0]), float(qi[1]), float(qi[2]))
            p1 = plate_w.GetInverse().Transform(c_world)
            s = 1.0 if (p1[k] - g["center"][k]) >= 0.0 else -1.0
            if self._snap_to_face:
                face = g["center"][k] + s * g["half"][k]
                p1 = Gf.Vec3d(p1[0], p1[1], p1[2]); p1[k] = face
            path = f"{SUCTION_JOINT_ROOT}/{SUCTION_JOINT_PREFIX}"
            j = UsdPhysics.FixedJoint.Define(stage, path)
            j.CreateBody0Rel().SetTargets([Sdf.Path(self._ee_prim_path)])
            j.CreateBody1Rel().SetTargets([Sdf.Path(payload_path)])
            j.CreateLocalPos0Attr().Set(Gf.Vec3f(float(c_local[0]), float(c_local[1]), float(c_local[2])))
            j.CreateLocalRot0Attr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
            j.CreateLocalPos1Attr().Set(Gf.Vec3f(float(p1[0]), float(p1[1]), float(p1[2])))
            j.CreateLocalRot1Attr().Set(qr)
            j.CreateCollisionEnabledAttr().Set(False)
            try: j.CreateExcludeFromArticulationAttr().Set(True)
            except Exception: pass
            self._joint_paths.append(path)
            self._attached_payload_path = payload_path
            print(f"[suction] ATTACHED {payload_path} with {n} cups: "
                  f"{[c[0] for c in engaged]} (mean_h={mean_h*self._mpu*1000:.1f}mm)")
            self._track_start(payload_path)
        except Exception as e:
            print(f"[suction] Attach error: {e}")

    def _record_plate_positions(self):
        self._plate_at_on = {}
        em = self._get_prim_world_transform(self._ee_prim_path)
        self._ee_at_on = em.ExtractTranslation() if em is not None else None
        for pth in self._payload_candidates:
            m = self._get_prim_world_transform(pth)
            if m is not None: self._plate_at_on[pth] = m.ExtractTranslation()

    def _track_start(self, payload_path):
        self._track = {"path": payload_path, "t0": time.monotonic(), "k": 0,
                       "ref_w": None, "ref_rel": None}

    def _track_step(self):
        tr = self._track
        if tr is None: return
        if self._attached_payload_path != tr["path"] or tr["k"] >= len(TRACK_TIMES):
            self._track = None; return
        dt = time.monotonic() - tr["t0"]
        if dt < TRACK_TIMES[tr["k"]]: return
        ee_w = self._get_prim_world_transform(self._ee_prim_path)
        pl_w = self._get_prim_world_transform(tr["path"])
        if ee_w is None or pl_w is None: return
        pw = pl_w.ExtractTranslation()
        rel = ee_w.RemoveScaleShear().GetInverse().Transform(pw)
        if tr["ref_w"] is None: tr["ref_w"], tr["ref_rel"] = pw, rel
        k = self._mpu * 1000.0
        dw = (pw - tr["ref_w"]) * k
        dr = (rel - tr["ref_rel"]) * k
        print(f"[track] t={dt:.2f}s  d_world(mm)=({dw[0]:.1f},{dw[1]:.1f},{dw[2]:.1f})  "
              f"d_in_link6(mm)=({dr[0]:.1f},{dr[1]:.1f},{dr[2]:.1f})")
        tr["k"] += 1

    def _detach_payload(self):
        if self._attached_payload_path is None: return
        try:
            stage = omni.usd.get_context().get_stage()
            self._remove_suction_joints(stage)
            print(f"[suction] DETACHED {self._attached_payload_path}")
        except Exception as e:
            print(f"[suction] Detach error: {e}")
        finally:
            self._attached_payload_path = None
            self._last_logged_count.clear()
            self._track = None
            self.detach_settle_until = time.monotonic() + DETACH_SETTLE_S

    def shutdown(self):
        try:
            if self._suction_enabled:
                stage = omni.usd.get_context().get_stage()
                self._remove_suction_joints(stage)
                self._attached_payload_path = None
                self._suction_on = False
        except Exception:
            pass

# ── 5. IsaacPlantBridge (dual socket) ───────────────────────────────
class IsaacPlantBridge:
    def __init__(self, plc_ip=PLC_IP):
        self.plc_ip = plc_ip
        self._client_rx = None
        self._client_tx = None
        self._connected_rx = False
        self._connected_tx = False

        self._lock = threading.Lock()
        self._running = False
        self._rx_thread = None
        self._tx_thread = None
        self._last_log = {}

        self.actual_pos_deg = np.zeros(NUM_JOINTS, dtype=np.float64)
        self.actual_vel_deg_s = np.zeros(NUM_JOINTS, dtype=np.float64)
        self.plant_ready = True
        self.plant_fault = False
        self.plant_homed = True
        self.plant_hw_estop = False
        self._physics_ticks = 0
        self._last_physics_time = 0.0
        self._hb_ticks_seen = 0

        self.rx_target_deg = np.zeros(NUM_JOINTS, dtype=np.float64)
        self.approved_pos_deg = np.zeros(NUM_JOINTS, dtype=np.float64)
        self._rx_axis_enable = False
        self._rx_estop = False
        self._rx_plc_state = 0
        self._last_valid_rx_time = 0.0
        self._last_plc_hb = None
        self._last_plc_hb_time = 0.0

        self.crc_errors = 0
        self.io_errors_rx = 0
        self.io_errors_tx = 0
        self._plant_hb = 0
        self._initialized_pos = False
        self._mb_suction_cmd = False
        self._last_applied_suction = None

        self._enc_buf = np.zeros((NUM_JOINTS * 2,), dtype=np.float64)
        self._enc_buf_lock = threading.Lock()
        self._enc_dirty = False
        self._target_out = np.zeros(NUM_JOINTS, dtype=np.float64)

    def start(self):
        if self._running: return
        self._running = True
        self._rx_thread = threading.Thread(target=self._rx_loop, daemon=True)
        self._tx_thread = threading.Thread(target=self._tx_loop, daemon=True)
        self._rx_thread.start()
        self._tx_thread.start()
        print(f"[IsaacPlant] Bridge started (RX + TX sockets) targeting PLC {self.plc_ip}")

    def stop(self):
        self._running = False
        if self._rx_thread: self._rx_thread.join(timeout=1.0)
        if self._tx_thread: self._tx_thread.join(timeout=1.0)
        self._drop_client_rx()
        self._drop_client_tx()
        self._mark_link_down()
        print("[IsaacPlant] Bridge stopped safely.")

    def set_plant_fault(self, value: bool):
        with self._lock: self.plant_fault = bool(value)

    def set_hw_estop(self, value: bool):
        with self._lock: self.plant_hw_estop = bool(value)

    def _log_throttled(self, key, msg, period_s=1.0):
        now = time.monotonic()
        if now - self._last_log.get(key, 0.0) >= period_s:
            self._last_log[key] = now
            print(msg)

    def _make_client(self, timeout=0.12):  # Fix #6: was 0.04
        return SimpleModbusTCP(self.plc_ip, PLC_PORT, timeout=timeout)

    def _drop_client_rx(self):
        c, self._client_rx = self._client_rx, None
        self._connected_rx = False
        if c is not None:
            try: c.close()
            except Exception: pass

    def _drop_client_tx(self):
        c, self._client_tx = self._client_tx, None
        self._connected_tx = False
        if c is not None:
            try: c.close()
            except Exception: pass

    def _mark_link_down(self):
        with self._lock:
            self._last_valid_rx_time = 0.0
            self._last_plc_hb = None
            self._rx_axis_enable = False
            self._rx_estop = False

    def command_allowed_locked(self, now):
        if now - self._last_valid_rx_time >= PLC_HB_TIMEOUT_S: return False
        if now - self._last_plc_hb_time >= PLC_HB_TIMEOUT_S: return False
        if not self._rx_axis_enable or self._rx_estop: return False
        if self._rx_plc_state in BLOCKING_PLC_STATES: return False
        return True

    def compute_physics_target(self, pos_deg, vel_deg_s, dt, settle_active=False, now=None):
        if now is None: now = time.monotonic()
        eff_dt = float(np.clip(dt, 0.0, 0.02)) if np.isfinite(dt) and dt > 0.0 else 0.02
        max_step = MAX_VEL_DEG_S * eff_dt
        with self._lock:
            if not self._initialized_pos or settle_active:
                self.rx_target_deg[:] = pos_deg
                self.approved_pos_deg[:] = pos_deg
                self._initialized_pos = True
                self._target_out[:] = pos_deg
                return self._target_out.copy()
            if self.command_allowed_locked(now):
                delta = self.rx_target_deg - pos_deg
                clamped_delta = np.clip(delta, -max_step, max_step)
                self.approved_pos_deg[:] = pos_deg + clamped_delta
                self._target_out[:] = self.approved_pos_deg
            else:
                self.rx_target_deg[:] = pos_deg
                self.approved_pos_deg[:] = pos_deg
                self._target_out[:] = pos_deg
        return self._target_out.copy()

    def push_encoder_from_physics(self, pos_deg, vel_deg_s, now):
        with self._enc_buf_lock:
            self._enc_buf[:NUM_JOINTS] = pos_deg
            self._enc_buf[NUM_JOINTS:] = vel_deg_s
            self._enc_dirty = True
        with self._lock:
            self.actual_pos_deg[:] = pos_deg
            self.actual_vel_deg_s[:] = vel_deg_s
            self._physics_ticks += 1
            self._last_physics_time = now

    def _rx_loop(self):
        backoff_s = 0.05
        while self._running:
            t_start = time.monotonic()
            if not self._connected_rx:
                try:
                    self._client_rx = self._make_client(timeout=0.020) 
                    self._client_rx.connect()
                    self._connected_rx = True
                    backoff_s = 0.05
                    self._log_throttled("rx_up", "[IsaacPlant] RX connected to PLC", 2.0)
                except Exception:
                    self._drop_client_rx()
                    self._mark_link_down()
                    time.sleep(backoff_s)
                    backoff_s = min(backoff_s * 2.0, 1.0)
                    continue
            try:
                raw_all = bytes(self._client_rx.read_input_registers_bytes(96, 33))
                raw_rx = raw_all[:64]
                self._mb_suction_cmd = (struct.unpack(">H", raw_all[64:66])[0] > 0)
                now = time.monotonic()
                if len(raw_rx) < 60:
                    raise IOError(f"short read: {len(raw_rx)}")
                j0, j1, j2, j3, j4, j5, plc_hb, plc_flags, plc_st, _pad, rx_crc = struct.unpack(
                    ">6diBBHI", raw_rx[:60])
                rx_pos = np.array([j0, j1, j2, j3, j4, j5], dtype=np.float64)
                calc_crc = zlib.crc32(raw_rx[:56]) & 0xFFFFFFFF
                if rx_crc == calc_crc and np.all(np.isfinite(rx_pos)):
                    axis_en = bool(plc_flags & 1)
                    estop = bool(plc_flags & 2)
                    with self._lock:
                        self._last_valid_rx_time = now
                        if self._last_plc_hb is None or plc_hb != self._last_plc_hb:
                            self._last_plc_hb = plc_hb
                            self._last_plc_hb_time = now
                        self._rx_axis_enable = axis_en
                        self._rx_estop = estop
                        self._rx_plc_state = plc_st
                        if axis_en and not estop and plc_st not in BLOCKING_PLC_STATES:
                            self.rx_target_deg[:] = rx_pos
                else:
                    with self._lock: self.crc_errors += 1
                    self._log_throttled("crc", "[IsaacPlant] Bad CRC from PLC", 2.0)
            except Exception as e:
                with self._lock: self.io_errors_rx += 1
                self._log_throttled("rx_io", f"[IsaacPlant] RX error: {e}", 1.0)
                self._drop_client_rx()
                self._mark_link_down()
                time.sleep(0.05)
                continue
            # 50Hz RX (aligned with ROS 2 20ms control cycle; reduced from 200Hz to avoid socket/GIL contention)
            sleep_time = 0.020 - (time.monotonic() - t_start)
            if sleep_time > 0: time.sleep(sleep_time)

    def _tx_loop(self):
        period = 1.0 / TX_RATE_HZ
        while self._running:
            t_start = time.monotonic()
            if not self._connected_tx:
                try:
                    self._client_tx = self._make_client(timeout=0.12)  # Fix #6
                    self._client_tx.connect()
                    self._connected_tx = True
                    self._log_throttled("tx_up", "[IsaacPlant] TX connected to PLC", 2.0)
                except Exception:
                    self._drop_client_tx()
                    time.sleep(0.05)
                    continue

            with self._enc_buf_lock:
                enc_snapshot = self._enc_buf.copy()
                self._enc_dirty = False

            now_fb = time.monotonic()
            with self._lock:
                # Fix #7: heartbeat always increments (not tied to physics ticks)
                self._plant_hb = (self._plant_hb + 1) & 0x7FFFFFFF
                physics_alive = (self._physics_ticks > 0 and
                                 (now_fb - self._last_physics_time) < PHYSICS_STALE_S)
                plant_hb = self._plant_hb
                p_flags = 0
                if self.plant_ready and physics_alive: p_flags |= 1
                if self.plant_fault: p_flags |= 2
                if self.plant_homed: p_flags |= 4
                if self.plant_hw_estop: p_flags |= 8

            payload_104 = enc_snapshot.astype('>f8').tobytes() + struct.pack(">iB3x", plant_hb, p_flags)
            tx_crc = zlib.crc32(payload_104) & 0xFFFFFFFF
            tx_buf = payload_104 + struct.pack(">I20x", tx_crc)

            try:
                self._client_tx.write_multiple_registers_bytes(36, bytes(tx_buf))
            except Exception as e:
                with self._lock: self.io_errors_tx += 1
                self._log_throttled("tx_io", f"[IsaacPlant] TX error: {e}", 1.0)
                self._drop_client_tx()
                time.sleep(0.05)
                continue

            sleep_time = period - (time.monotonic() - t_start)
            if sleep_time > 0: time.sleep(sleep_time)

# ── 6. Robot discovery & physics loop ───────────────────────────────
def find_robot_root():
    if ROBOT_PRIM_PATH is not None: return ROBOT_PRIM_PATH
    stage = omni.usd.get_context().get_stage()
    for prim in stage.Traverse():
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            path = str(prim.GetPath())
            print(f"[IsaacPlant] Found ArticulationRoot: {path}")
            return path
    raise RuntimeError("No robot found!")

robot_cfg = load_robot_cfg(ROBOT_CFG_PATH)
robot_path = find_robot_root()

plant_bridge = IsaacPlantBridge(plc_ip=PLC_IP)
plant_bridge.start()
suction_mgr = SuctionManager(robot_cfg)

sim_view = None
art_view = None
joint_sensor = None
cached_full_targets = None
robot_indices = np.zeros(1, dtype=np.uint32)

_target_rad_buf = np.zeros(NUM_JOINTS, dtype=np.float64)
_pos_rad_buf = np.zeros(NUM_JOINTS, dtype=np.float64)
_vel_rad_buf = np.zeros(NUM_JOINTS, dtype=np.float64)

_perf_times = []

def on_physics_step(dt):
    global sim_view, art_view, joint_sensor, cached_full_targets
    if PERF_LOG:
        _t0 = time.perf_counter()

    if sim_view is None:
        sim_view = tensors.create_simulation_view("numpy")
        if sim_view is None: return
        art_view = sim_view.create_articulation_view(robot_path)
        cached_full_targets = art_view.get_dof_position_targets().copy()
        try:
            kps = art_view.get_dof_stiffnesses()
            kds = art_view.get_dof_dampings()
            for j in range(min(NUM_JOINTS, kps.shape[1])):
                ratio = 0.15 if j == 2 else 0.08
                if kps[0, j] > 0.0 and kds[0, j] < ratio * kps[0, j]:
                    kds[0, j] = ratio * kps[0, j]
            art_view.set_dof_dampings(kds, robot_indices)
        except Exception as exc:
            print(f"[IsaacPlant] Damping adjust failed: {exc}")
        if JOINT_SENSOR_AVAILABLE:
            try:
                joint_sensor = JointStateSensor(path=robot_path, enabled=True)
                print("[IsaacPlant] JointStateSensor active (fast path).")
            except Exception as e:
                print(f"[IsaacPlant] JointStateSensor init failed: {e}")
        print("[IsaacPlant] Physics view initialized!")

    pos_deg = None
    vel_deg_s = None
    if joint_sensor is not None:
        try:
            reading = joint_sensor.get_sensor_reading()
            if reading.is_valid:
                np.multiply(reading.positions[:NUM_JOINTS], RAD2DEG, out=_pos_rad_buf)
                np.multiply(reading.velocities[:NUM_JOINTS], RAD2DEG, out=_vel_rad_buf)
                pos_deg = _pos_rad_buf
                vel_deg_s = _vel_rad_buf
        except Exception:
            pos_deg = None
    if pos_deg is None:
        pos_rad = art_view.get_dof_positions()[0, :NUM_JOINTS]
        vel_rad = art_view.get_dof_velocities()[0, :NUM_JOINTS]
        np.multiply(pos_rad, RAD2DEG, out=_pos_rad_buf)
        np.multiply(vel_rad, RAD2DEG, out=_vel_rad_buf)
        pos_deg = _pos_rad_buf
        vel_deg_s = _vel_rad_buf

    now = time.monotonic()
    plant_bridge.push_encoder_from_physics(pos_deg, vel_deg_s, now)

    settle_active = now < suction_mgr.detach_settle_until
    target_deg = plant_bridge.compute_physics_target(
        pos_deg, vel_deg_s, dt, settle_active=settle_active, now=now
    )

    np.multiply(target_deg, DEG2RAD, out=_target_rad_buf)
    cached_full_targets[0, :NUM_JOINTS] = _target_rad_buf
    art_view.set_dof_position_targets(cached_full_targets, robot_indices)

    mb_cmd = bool(getattr(plant_bridge, "_mb_suction_cmd", False))
    if mb_cmd != getattr(plant_bridge, "_last_applied_suction", None):
        plant_bridge._last_applied_suction = mb_cmd
        suction_mgr.set_suction_state(mb_cmd)
    suction_mgr.step()

    if PERF_LOG:
        _perf_times.append(time.perf_counter() - _t0)
        if len(_perf_times) >= 600:
            import json
            arr = np.array(_perf_times) * 1000.0
            stats = {
                "samples": int(len(arr)),
                "mean_ms": round(float(np.mean(arr)), 3),
                "p50_ms":  round(float(np.percentile(arr, 50)), 3),
                "p90_ms":  round(float(np.percentile(arr, 90)), 3),
                "p95_ms":  round(float(np.percentile(arr, 95)), 3),
                "p99_ms":  round(float(np.percentile(arr, 99)), 3),
                "max_ms":  round(float(np.max(arr)), 3),
            }
            print(f"[perf] step_ms: mean={stats['mean_ms']} | P50={stats['p50_ms']} | "
                  f"P90={stats['p90_ms']} | P95={stats['p95_ms']} | P99={stats['p99_ms']} | max={stats['max_ms']}")
            try:
                with open("/workspace/isaac_step_metrics.json", "w") as jf:
                    json.dump(stats, jf, indent=2)
            except Exception:
                pass
            _perf_times.clear()

def on_timeline_event(e):
    global sim_view, art_view, joint_sensor, cached_full_targets
    if e.type == int(omni.timeline.TimelineEventType.STOP):
        sim_view = None
        art_view = None
        joint_sensor = None
        cached_full_targets = None
        suction_mgr.shutdown()
        with plant_bridge._lock:
            plant_bridge._initialized_pos = False

timeline_sub = omni.timeline.get_timeline_interface().get_timeline_event_stream().create_subscription_to_pop(
    on_timeline_event)
physx_sub = omni.physx.get_physx_interface().subscribe_physics_step_events(on_physics_step)

# Fix #4: register in builtins for next-run cleanup
builtins._active_plant_bridge = plant_bridge
builtins._active_suction_mgr = suction_mgr
builtins._active_timeline_sub = timeline_sub
builtins._active_physx_sub = physx_sub

print("[IsaacPlant] Ready! Press PLAY in Isaac Sim.")
