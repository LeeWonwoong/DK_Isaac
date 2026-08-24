#!/usr/bin/env python
"""
datagen/run_datagen.py — Isaac Sim + Pegasus + PX4 data-generation engine
===========================================================================
Adapted from the user's Issacsim-rhukf/run_sim.py (attack machinery removed;
scenario-driven wind + TRUE-MASS injection + 50 Hz dataset logging added).

!! REQUIRES the Isaac Sim python environment (ISAACSIM_PYTHON) with Pegasus
!! and px4_msgs — NOT runnable in a plain python env. The logic mirrors the
!! user's verified run_sim.py; items marked [VERIFY-IN-SIM] must be checked
!! once live (frame conventions), using the dataset validation checklist in
!! README (1-step propagation error must be ~1e-3 m on nominal segments).

Terminal 1:  ISAACSIM_PYTHON datagen/run_datagen.py --headless 1 --out data
Terminal 2:  python datagen/commander.py --n_train 200 --n_heldout 50

ROS topics (commander -> sim):
  /datagen/scenario   String(JSON): scenario dict + {"traj_id", "split"}
  /datagen/control    String: "start_log" | "stop_save" | "reset" | "shutdown"
Sim -> commander:
  /gt/odometry        50 Hz ground truth (commander uses it for progress checks)
"""
import argparse
import json
import os
import sys
import time

parser = argparse.ArgumentParser()
parser.add_argument("--headless", type=int, default=1)
parser.add_argument("--speed", type=float, default=1.0,
                    help="requested real-time factor (lockstep permitting)")
parser.add_argument("--px4_ns", type=str, default="auto")
parser.add_argument("--out", type=str, default="data")
_pre_args, _ = parser.parse_known_args()

# ── Isaac Sim bootstrap (must precede pxr/omni imports) ──
from isaacsim import SimulationApp                                   # noqa: E402
simulation_app = SimulationApp({"headless": bool(_pre_args.headless)})

import carb                                                           # noqa: E402
import omni.timeline                                                  # noqa: E402
import omni.usd                                                       # noqa: E402
from pxr import Gf, UsdPhysics                                        # noqa: E402
import numpy as np                                                    # noqa: E402
from omni.isaac.core.world import World                               # noqa: E402
from omni.isaac.core.prims import RigidPrimView                       # noqa: E402
from scipy.spatial.transform import Rotation                          # noqa: E402

import rclpy                                                          # noqa: E402
from rclpy.node import Node                                           # noqa: E402
from rclpy.qos import (QoSProfile, ReliabilityPolicy, DurabilityPolicy,
                       HistoryPolicy)                                 # noqa: E402
from std_msgs.msg import Bool, Float32, Float32MultiArray, Int32, String  # noqa: E402
from nav_msgs.msg import Odometry                                     # noqa: E402
from px4_msgs.msg import VehicleThrustSetpoint, VehicleTorqueSetpoint  # noqa: E402

from pegasus.simulator.params import ROBOTS, SIMULATION_ENVIRONMENTS  # noqa: E402
from pegasus.simulator.logic.backends.px4_mavlink_backend import (
    PX4MavlinkBackend, PX4MavlinkBackendConfig)                       # noqa: E402
from pegasus.simulator.logic.vehicles.multirotor import (
    Multirotor, MultirotorConfig)                                     # noqa: E402
from pegasus.simulator.logic.interface.pegasus_interface import (
    PegasusInterface)                                                 # noqa: E402
from pegasus.simulator.logic.thrusters import QuadraticThrustCurve    # noqa: E402
from pegasus.simulator.logic.dynamics import LinearDrag               # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from datagen.wind import WindModel                                    # noqa: E402
from datagen.traj_logger import TrajLogger                            # noqa: E402

_HERE = os.path.dirname(os.path.abspath(__file__))


def load_calibration(path=None):
    with open(path or os.path.join(_HERE, "calibration.json")) as f:
        return json.load(f)


# PX4 body frame is FRD; our model/state is FLU.  [VERIFY-IN-SIM]
# tau_flu = (tau_x, -tau_y, -tau_z)_frd ; thrust: |z_frd| points up in FLU.
FRD_TO_FLU = np.array([1.0, -1.0, -1.0])


def to_physical_u(thrust_sp, torque_sp, calib):
    """PX4 normalized setpoints -> physical [T(N), tau_x, tau_y, tau_z (Nm)]
    (same mapping as the user's env/ukf_filter.to_physical_u, + FRD->FLU).
    Q250 정합(2026-08-20): C_torque 는 x/y 분리값 우선 (3.261/3.10),
    구 json 호환으로 C_torque_xy 폴백."""
    u = np.zeros(4)
    u[0] = abs(thrust_sp[2]) * calib["C_thrust"]
    tau = torque_sp * FRD_TO_FLU
    u[1] = tau[0] * calib.get("C_torque_x", calib.get("C_torque_xy"))
    u[2] = tau[1] * calib.get("C_torque_y", calib.get("C_torque_xy"))
    u[3] = tau[2] * calib["C_torque_z"]
    return u


class DatagenApp:
    def __init__(self, args):
        self.args = args
        self.sim_time = 0.0
        self.physics_dt = 1.0 / 250.0            # cfg.physics_hz
        self.log_every = 5                        # 250 Hz / 5 = 50 Hz (cfg.log_hz)
        self.calib = load_calibration()
        # Q250 정합 json 은 drone 블록에 총 비행질량(로터 포함) 1.340 을 든다
        self.mass_nominal = float(self.calib.get("drone", {}).get(
            "mass", self.calib.get("mass", 1.372)))

        self.cmd_thrust = np.zeros(3)
        self.cmd_torque = np.zeros(3)

        self.scenario = None                      # active scenario dict
        self.split = "train"
        self.traj_id = 0
        self.traj_t0 = 0.0                        # sim_time at start_log
        self.mass_applied = False
        self.needs_reset = False
        self.stop_sim = False

        # ── DK collision project: 충격 + 누적 페이로드 상태 ──
        # 수동 충격(/datagen/impact, 키보드 테스트용): sim_time 절대창 리스트
        self._manual_impacts = []                 # [{"t0","t1","force":np[3]}]
        self._impact_force_now = np.zeros(3)      # 현재 인가 중 힘 (truth 발행용)
        # 누적 페이로드 블록: 시나리오 payload_events + /datagen/payload 수동
        self._payloads = []                       # [{"mass","type"}]
        self._payload_last = {"type": 0, "code": 0, "t": 0.0, "cmds": 0}

        self.logger = TrajLogger(args.out)
        # Load the PROJECT config by absolute path. A bare `import config`
        # inside Isaac's python.sh resolves to the bundled cv2/config.py
        # (pip_prebundle shadows the project root) and crashes the loader.
        import importlib.util as _ilu
        _cfg_path = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                 "..", "config.py")
        _spec = _ilu.spec_from_file_location("afir_project_config", _cfg_path)
        _mod = _ilu.module_from_spec(_spec); _spec.loader.exec_module(_mod)
        _c = _mod.Config()
        self._cfg = _c
        self.amb_turb = float(getattr(_c, "ambient_turb_std", 0.0))
        self.amb_bw = float(getattr(_c, "ambient_turb_bw", 2.0))
        self.wind = WindModel({}, turb_intensity=self.amb_turb,
                              turb_bw=self.amb_bw)

        # ── ROS ──
        rclpy.init()
        self.ros_node = Node("datagen_engine")
        self.gt_pub = self.ros_node.create_publisher(Odometry, "/gt/odometry", 10)
        self.ros_node.create_subscription(String, "/datagen/scenario",
                                          self._cb_scenario, 10)
        self.ros_node.create_subscription(String, "/datagen/control",
                                          self._cb_control, 10)
        # DK collision project: 키보드 injector(테스트용) 명령 토픽.
        # 자동 수집에서는 같은 이벤트가 scenario dict 로 들어온다.
        self.ros_node.create_subscription(String, "/datagen/impact",
                                          self._cb_impact_cmd, 10)
        self.ros_node.create_subscription(String, "/datagen/payload",
                                          self._cb_payload_cmd, 10)
        # truth 발행 (50 Hz, 로그 블록에서) — woong sim_logger_unified 호환.
        # 엔진이 단일 발행자: 자동(시나리오)이든 수동(키보드)이든 실제로
        # 인가된 값이 찍힌다.
        self.force_truth_pub = self.ros_node.create_publisher(
            Float32MultiArray, "/external_force_truth", 10)
        self.payload_truth_pub = self.ros_node.create_publisher(
            Float32MultiArray, "/payload_event_truth", 10)
        self.payload_mass_pub = self.ros_node.create_publisher(
            Float32, "/payload_total_mass", 10)
        self.payload_count_pub = self.ros_node.create_publisher(
            Int32, "/payload_box_count", 10)
        self.payload_deployed_pub = self.ros_node.create_publisher(
            Bool, "/payload_deployed", 10)
        self.wind_truth_pub = self.ros_node.create_publisher(
            Float32MultiArray, "/wind_truth", 10)
        # 합산 외란 참값 d_k (실기에선 못 얻는 GT): [F_ext(3) world N,
        # m_true, Δm]. 가속도 수준 d 는 이 채널 + u + 자세로 오프라인 조립.
        self.dist_truth_pub = self.ros_node.create_publisher(
            Float32MultiArray, "/disturbance_truth", 10)
        px4_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.VOLATILE,
                             history=HistoryPolicy.KEEP_LAST, depth=5)
        ns = self._resolve_ns(args.px4_ns)
        self.ros_node.create_subscription(
            VehicleThrustSetpoint, f"{ns}/fmu/out/vehicle_thrust_setpoint",
            lambda m: self.cmd_thrust.__setitem__(slice(None), m.xyz[:3]), px4_qos)
        self.ros_node.create_subscription(
            VehicleTorqueSetpoint, f"{ns}/fmu/out/vehicle_torque_setpoint",
            lambda m: self.cmd_torque.__setitem__(slice(None), m.xyz[:3]), px4_qos)
        carb.log_warn(f"[datagen] PX4 namespace = '{ns}'")

        # ── world / vehicle (same as user's run_sim.py) ──
        self.timeline = omni.timeline.get_timeline_interface()
        self.pg = PegasusInterface()
        self.pg._world = World(**self.pg._world_settings)
        self.world = self.pg.world
        # ── Q250 정합 ① PX4 파라미터 (SIM_ALIGNMENT / rhukf run_sim.py 이식)
        #   rcS 가 PX4_PARAM_* env 를 param set 으로 소비 (rcS:129~134),
        #   Pegasus px4_launch_tool 이 os.environ 을 SITL 에 그대로 전달.
        #   MPC_*: 실기 Q250 폐루프 속도 제한 (px4_field/PX4_6.params 실측 덤프)
        #   THR_MDL_FAC 0.78: Iris T∝ω²(호버 0.56) 를 선형화해 실기 호버 0.33
        #   에 정합 (sim 호버 0.326 검증). ⚠ 값 변경 = 폐루프 변경.
        _PX4_ALIGN = {
            'MPC_XY_VEL_MAX':   2.0,
            'MPC_XY_CRUISE':    2.0,
            'MPC_VEL_MANUAL':   2.0,
            'MPC_XY_VEL_ALL':   2.0,    # 일괄키 — 개별키를 덮어씀
            'MPC_Z_VEL_ALL':    3.0,
            'MPC_Z_VEL_MAX_UP': 3.0,
            'MPC_Z_VEL_MAX_DN': 2.25,
            'MPC_Z_V_AUTO_UP':  3.0,
            'MPC_Z_V_AUTO_DN':  2.25,
            'MPC_TKO_SPEED':    1.8,
            'MPC_LAND_SPEED':   1.5,
            'THR_MDL_FAC':      float(os.environ.get('THR_MDL_FAC', '0.78')),
        }
        for _k, _v in _PX4_ALIGN.items():
            os.environ[f'PX4_PARAM_{_k}'] = str(_v)
        carb.log_warn('[PX4LIM] Q250 정합 파라미터 주입: ' +
                      ', '.join(f'{k}={v}' for k, v in _PX4_ALIGN.items()))

        self.pg.load_environment(SIMULATION_ENVIRONMENTS["Flat Plane"])
        config_multirotor = MultirotorConfig()

        # ── Q250 정합 ② 로터/항력 (⚠ iris.py 는 죽은 코드 — 여기가 유일한
        #   진짜 지점, SIM_ALIGNMENT §1 함정 참조).
        #   rotor_k 8.54858e-6: T/W 3.15 ≈ 실기 3.0 (기본값 유지, 명시)
        #   ROTOR_CM 7.2e-7: yaw 권한 — sim C_torque_z 1.195, 실기 1.378 (−13%)
        #   drag [0.35, 0.40, 0]: 실기 F4 등속법 (x 미확정·잠정, y 0.397)
        _rk = float(os.environ.get('ROTOR_K', '8.54858e-6'))
        _cm = float(os.environ.get('ROTOR_CM', '7.2e-7'))
        _dg = [float(v) for v in
               os.environ.get('DRAG_XYZ', '0.35,0.40,0.0').split(',')]
        config_multirotor.thrust_curve = QuadraticThrustCurve({
            'rotor_constant': [_rk] * 4,
            'rolling_moment_coefficient': [_cm] * 4,
        })
        config_multirotor.drag = LinearDrag(_dg)
        carb.log_warn(f"[ROTOR] rotor_k={_rk:.5e}  rolling_moment_c={_cm:.5e}"
                      f"  drag={_dg}")

        mavlink_config = PX4MavlinkBackendConfig({
            "vehicle_id": 0, "px4_autolaunch": True,
            "px4_dir": self.pg.px4_path,
            "px4_vehicle_model": self.pg.px4_default_airframe})
        config_multirotor.backends = [PX4MavlinkBackend(mavlink_config)]
        self.vehicle = Multirotor(
            "/World/quadrotor", ROBOTS["Iris"], 0, [0.0, 0.0, 0.07],
            Rotation.from_euler("XYZ", [0, 0, 0], degrees=True).as_quat(),
            config=config_multirotor)
        self.world.reset()
        self.stage = omni.usd.get_context().get_stage()

        self.body_view = None
        self.rotor_view = None
        # body-calib 실패 시에도 _set_mass 가 안전하게 동작하는 기본값
        self._rotor_mass = 0.0
        self._com_base = np.zeros(3)
        self._setup_body_view()

        # ── Q250 정합 ③ 모터 1차 지연 (실기 τ≈23 ms; a2 0.663 검증값)
        _tau_sym = float(os.environ.get('MOTOR_TAU', '0.014') or 0.0)
        _tau_up = float(os.environ.get('MOTOR_TAU_UP', '0') or 0.0) or _tau_sym
        _tau_dn = float(os.environ.get('MOTOR_TAU_DOWN', '0') or 0.0) or _tau_sym
        self._install_motor_lag(_tau_up, _tau_dn)

        # ── Q250 정합 ④ 질량 1.340(로터 보정) + 관성 + COM(결합 K 재현)
        self._apply_body_calib('[init]')

        # Floor guides + overview camera for GUI runs (HEADLESS=0). Never
        # created in headless datagen, so the generated data is unchanged.
        if not int(getattr(args, "headless", 1)):
            self._setup_manual_visuals()

    # ---------------- ROS callbacks ----------------
    def _cb_scenario(self, msg):
        try:
            d = json.loads(msg.data)
            self.scenario = d
            self.split = d.get("split", "train")
            self.traj_id = int(d.get("traj_id", self.traj_id))
            # Light ambient wind. Held-out rows carry an EXPLICIT value from
            # heldout_plan (so the paper trajectories are deterministic);
            # training rows draw one per trajectory from the configured range.
            if "ambient_turb_std" in d:
                _ti = float(d["ambient_turb_std"])           # planned
            else:
                _tr = getattr(self._cfg, "ambient_turb_std_range", None)
                if _tr:
                    _rng = np.random.default_rng(int(d.get("seed", 0)) + 9973)
                    _ti = float(_rng.uniform(*_tr))
                else:
                    _ti = self.amb_turb
                d["ambient_turb_std"] = _ti                  # log into the meta
            self.wind = WindModel(d, seed=int(d.get("seed", 0)),
                                  turb_intensity=_ti, turb_bw=self.amb_bw)
            self.mass_applied = False
            self._payloads.clear()
            self._manual_impacts.clear()
            self._impact_force_now = np.zeros(3)
            self._set_mass(self.mass_nominal, com=[0.0, 0.0, 0.0],
                           inertia_scale=1.0)
            carb.log_warn(f"[datagen] scenario #{self.traj_id} "
                          f"({d.get('type')}, {d.get('pattern')}, {self.split})")
        except Exception as e:
            carb.log_error(f"scenario parse fail: {e}")

    def _cb_control(self, msg):
        cmd = msg.data.strip()
        if cmd == "start_log":
            consts = dict(mass_nominal=self.mass_nominal,
                          dt=self.physics_dt * self.log_every,
                          source="isaac_pegasus_px4",
                          calibration=self.calib)
            self.logger.start(self.scenario or {}, consts)
            self.traj_t0 = self.sim_time
        elif cmd == "stop_save":
            self.logger.stop_save(self.split, self.traj_id)
        elif cmd == "reset":
            self.needs_reset = True
        elif cmd == "shutdown":
            self.stop_sim = True

    # ---------------- DK collision: impact / payload ----------------

    _PAYLOAD_TYPES = (0.10, 0.20, 0.35, 0.50, 0.70)   # woong 5단계 [kg]

    def _payload_type_of(self, mass):
        """질량 → woong type 번호(1~5, 최근접)."""
        return 1 + int(np.argmin([abs(mass - m) for m in self._PAYLOAD_TYPES]))

    def _cb_impact_cmd(self, msg):
        """수동 충격 (nodes/force_injector.py). JSON:
        {"impulse_ns", "dir_rad", "duration_s"} 또는 {"cancel": true}."""
        try:
            d = json.loads(msg.data)
            if d.get("cancel"):
                self._manual_impacts.clear()
                carb.log_warn("[IMPACT] 수동 충격 전체 취소")
                return
            J = float(d.get("impulse_ns", 2.0))
            dur = max(1e-3, float(d.get("duration_s", 0.15)))
            th = float(d.get("dir_rad", 0.0))
            F = J / dur
            self._manual_impacts.append({
                "t0": self.sim_time, "t1": self.sim_time + dur,
                "force": np.array([F * np.cos(th), F * np.sin(th), 0.0])})
            carb.log_warn(f"[IMPACT] ⚡ 수동 J={J:.1f} N·s → F={F:.0f} N "
                          f"@ {np.degrees(th):.0f}°, {dur * 1e3:.0f} ms")
        except Exception as e:
            carb.log_error(f"impact cmd parse fail: {e}")

    def _cb_payload_cmd(self, msg):
        """수동 페이로드 (nodes/payload_injector.py). JSON:
        {"action": "add", "mass": 0.2} | {"action": "clear"}."""
        try:
            d = json.loads(msg.data)
            t_traj = self.sim_time - self.traj_t0 if self.logger.active else 0.0
            if d.get("action") == "clear":
                n = len(self._payloads)
                self._payloads.clear()
                self._payload_last.update(type=0, code=2, t=t_traj)
                self._payload_last["cmds"] += 1
                self._apply_total_payload(attach_mass=None)
                carb.log_warn(f"[PAYLOAD] 🟢 전체 제거 ({n}개)")
                return
            m = float(d.get("mass", 0.10))
            self._payloads.append({"mass": m, "type": self._payload_type_of(m)})
            self._payload_last.update(type=self._payload_type_of(m), code=1,
                                      t=t_traj)
            self._payload_last["cmds"] += 1
            self._apply_total_payload(attach_mass=m)
        except Exception as e:
            carb.log_error(f"payload cmd parse fail: {e}")

    def _apply_total_payload(self, attach_mass=None):
        """누적 페이로드 합을 실물리 질량으로 반영. attach_mass 가 주어지면
        블록 낙하 접촉의 하강 운동량 임펄스(Δv_z)도 인가. PX4 는 계속
        nominal 을 믿는다 — 원하는 모델 불일치."""
        total = self.mass_nominal + sum(p["mass"] for p in self._payloads)
        self._set_mass(total)
        if attach_mass:
            v_att = float(getattr(self._cfg, "payload_attach_speed", 2.5))
            dv = attach_mass * v_att / total
            self._apply_pickup_impulse(
                {"impulse_z": dv, "impulse_xy": 0.0, "impulse_dir": 0.0},
                self.sim_time - self.traj_t0 if self.logger.active else 0.0)
        carb.log_warn(f"[PAYLOAD] 🔴 누적 {len(self._payloads)}개 → 총질량 "
                      f"{total:.3f} kg (+{total - self.mass_nominal:.2f})")

    def _impact_force_at(self, t_traj):
        """현재 스텝에 인가할 충격 힘 합 (시나리오 창 + 수동 큐)."""
        f = np.zeros(3)
        sc = self.scenario or {}
        if self.logger.active:
            for im in sc.get("impacts", []):
                d = max(1e-3, float(im.get("duration_s", 0.15)))
                if im["start_s"] <= t_traj < im["start_s"] + d:
                    F = float(im["impulse_ns"]) / d
                    th = float(im["dir_rad"])
                    f += F * np.array([np.cos(th), np.sin(th), 0.0])
        if self._manual_impacts:
            self._manual_impacts = [w for w in self._manual_impacts
                                    if w["t1"] > self.sim_time]
            for w in self._manual_impacts:
                if w["t0"] <= self.sim_time:
                    f += w["force"]
        return f

    def _publish_truth(self, w_vel, w_force, m_true):
        """woong 호환 truth 토픽 + 외란 참값 (50 Hz). 로거 노드
        (sim_logger_unified)가 이걸 받아 .mat 에 저장한다."""
        m = Float32MultiArray()
        m.data = [float(x) for x in self._impact_force_now]
        self.force_truth_pub.publish(m)

        counts = [0, 0, 0, 0, 0]
        for p in self._payloads:
            counts[p["type"] - 1] += 1
        total = sum(p["mass"] for p in self._payloads)
        last = self._payload_last
        pt = Float32MultiArray()
        pt.data = [float(total), float(len(self._payloads)),
                   *[float(c) for c in counts],
                   float(last["type"]), float(last["code"]), float(last["t"]),
                   float(last["cmds"]), 0.0]
        self.payload_truth_pub.publish(pt)
        tm = Float32(); tm.data = float(total)
        self.payload_mass_pub.publish(tm)
        bc = Int32(); bc.data = len(self._payloads)
        self.payload_count_pub.publish(bc)
        dp = Bool(); dp.data = len(self._payloads) > 0
        self.payload_deployed_pub.publish(dp)
        wt = Float32MultiArray()
        wt.data = [float(x) for x in w_vel] + [float(x) for x in w_force]
        self.wind_truth_pub.publish(wt)
        # d_k 참값: 인가된 외생 힘 합(바람 항력 + 충격) + 질량 불일치
        f_ext = np.asarray(w_force) + self._impact_force_now
        dt_msg = Float32MultiArray()
        dt_msg.data = [float(f_ext[0]), float(f_ext[1]), float(f_ext[2]),
                       float(m_true), float(m_true - self.mass_nominal)]
        self.dist_truth_pub.publish(dt_msg)

    def _resolve_ns(self, configured):
        if configured != "auto":
            return configured
        try:  # best-effort autodetect (mirrors user's repo)
            time.sleep(1.0)
            for name, _ in self.ros_node.get_topic_names_and_types():
                if name.endswith("/fmu/out/vehicle_thrust_setpoint"):
                    return name.rsplit("/fmu", 1)[0]
        except Exception:
            pass
        return ""

    # ---------------- physics helpers ----------------
    def _setup_manual_visuals(self):
        """Floor guides + tilted overview camera (GUI runs only).

        Visual-only USD prims (no physics APIs), so nothing collides and the
        logged data is bit-identical to a headless run.

          * bright-green rectangle .... UWB anchor square (hard boundary)
          * orange poles + ticks ...... anchor positions; ticks at 1.5 / 2.0 m
                                        (green, recommended band) and 2.5 m
                                        (orange, ceiling below the 3 m plane)
          * cyan square ............... 4.4 m lap guide for the payload /
                                        nominal runs (one lap ~14 s at the
                                        measured 1.25 m/s cruise)
          * magenta centre line ....... 5 m straight traverse for the wind
                                        runs, along the wind axis (y = mid).
                                        White puck = START (upwind end): with
                                        dir 180 deg the gust pushes -x, so
                                        flying east->west needs no lateral
                                        correction at all.

        Camera tilt/height are env-tunable so the pilot can trade off the
        top-down view (x-y placement) against the side view (altitude):
            MANUAL_CAM_TILT=50 MANUAL_CAM_H=15 bash datagen/launch_manual.sh ...
        """
        try:
            import os as _os
            from pxr import UsdGeom, Gf
            stage = self.stage
            root = "/World/ManualAids"
            UsdGeom.Scope.Define(stage, root)

            anchors = [tuple(a) for a in self._cfg.anchors]
            xs = [a[0] for a in anchors]
            ys = [a[1] for a in anchors]
            x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)
            cx, cy = 0.5 * (x0 + x1), 0.5 * (y0 + y1)

            def _cube(name, pos, half, color):
                p = UsdGeom.Cube.Define(stage, f"{root}/{name}")
                xf = UsdGeom.Xformable(p.GetPrim())
                xf.ClearXformOpOrder()
                xf.AddTranslateOp().Set(Gf.Vec3d(*pos))
                xf.AddScaleOp().Set(Gf.Vec3f(*half))   # Cube size=2 -> half-extent
                p.GetDisplayColorAttr().Set([Gf.Vec3f(*color)])

            # ── anchor square (hard boundary) ──
            t, zs = 0.06, 0.02
            green = (0.10, 0.90, 0.20)
            _cube("edge_ymin", (cx, y0, zs), ((x1 - x0) / 2 + t, t, zs), green)
            _cube("edge_ymax", (cx, y1, zs), ((x1 - x0) / 2 + t, t, zs), green)
            _cube("edge_xmin", (x0, cy, zs), (t, (y1 - y0) / 2 + t, zs), green)
            _cube("edge_xmax", (x1, cy, zs), (t, (y1 - y0) / 2 + t, zs), green)

            # ── anchors: pole + head, plus altitude ticks on the tall pair ──
            for i, (ax, ay, az) in enumerate(anchors):
                h = max(az, 0.4)
                _cube(f"anchor{i}_pole", (ax, ay, h / 2),
                      (0.03, 0.03, h / 2), (1.0, 0.55, 0.10))
                _cube(f"anchor{i}_head", (ax, ay, az if az > 0 else 0.4),
                      (0.09, 0.09, 0.09), (1.0, 0.35, 0.05))
                if az <= 0:
                    continue
                for zt, col in ((1.5, (0.1, 0.9, 0.2)), (2.0, (0.1, 0.9, 0.2)),
                                (2.5, (1.0, 0.55, 0.1))):
                    if zt < az:
                        _cube(f"tick{i}_{int(zt * 10)}", (ax, ay, zt),
                              (0.16, 0.16, 0.015), col)

            # ── AIRBORNE 3-D reference paths (v13.1): the guide the pilot
            # actually FLIES, drawn at altitude with the desired z profile
            # baked in, plus ">" chevrons showing the travel direction.
            # (Floor markings could not convey the z choreography.)
            import math as _m

            def _chevron(name, pos, yaw_deg, color, size=0.16):
                """">"-shaped direction marker at `pos`, tip pointing
                toward `yaw_deg` (0 = +x, CCW)."""
                for si, off in ((1, 150.0), (2, -150.0)):
                    ang = _m.radians(yaw_deg + off)
                    cxy = (pos[0] + 0.5 * size * _m.cos(ang),
                           pos[1] + 0.5 * size * _m.sin(ang), pos[2])
                    p = UsdGeom.Cube.Define(stage, f"{root}/{name}_{si}")
                    xf = UsdGeom.Xformable(p.GetPrim())
                    xf.ClearXformOpOrder()
                    xf.AddTranslateOp().Set(Gf.Vec3d(*cxy))
                    xf.AddRotateZOp().Set(yaw_deg + off)
                    xf.AddScaleOp().Set(Gf.Vec3f(0.5 * size, 0.022, 0.022))
                    p.GetDisplayColorAttr().Set([Gf.Vec3f(*color)])

            def _dotted_path(name, pts, color, half=0.035):
                for k, q in enumerate(pts):
                    _cube(f"{name}_{k:03d}", tuple(q), (half, half, half), color)

            # ① lap path (mass / nominal): 4.4 m square at altitude, CCW from
            #   the SW corner, with the z choreography built in:
            #     side 1 (S, +x): climb 1.5 -> 1.9   (be HIGH before pickup)
            #     side 2 (E, +y): hold 1.9           (6 s pickup lands here)
            #     side 3 (N, -x): descend 1.9 -> 1.5
            #     side 4 (W, -y): hold 1.5
            # v17.1 RISING HELIX (mass): one CCW revolution about the field
            # centre, radius 2.7 m, z 0.5 -> 2.5 baked into the turn. Each
            # heading is visited once at a unique altitude, so the flown path
            # never overlaps itself (UIFM-style spatially separated impact),
            # while staying in the heldout-helical dynamics class
            # (continuous centripetal accel -> mass error keeps expressing).
            cyan = (0.15, 0.65, 1.00)
            cx0, cy0 = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
            rhx = 2.7
            nphx = 44
            hx = []
            for k in range(nphx + 1):
                th = 2 * _m.pi * k / nphx - 0.5 * _m.pi   # start due south
                hx.append((cx0 + rhx * _m.cos(th), cy0 + rhx * _m.sin(th),
                           0.5 + 2.0 * (k / nphx)))
            _dotted_path("helix3d", hx, cyan)
            _cube("lap_startpuck", hx[0], (0.10, 0.10, 0.10),
                  (1.0, 1.0, 1.0))                # white = START (south, 0.5m)
            for kf in (0.25, 0.5, 0.75):
                q = hx[int(kf * nphx)]
                th = 2 * _m.pi * kf - 0.5 * _m.pi
                _chevron(f"helixdir_{int(kf*100)}", q,
                         _m.degrees(th) + 90.0, cyan)

            # ② wind path: 5 m straight traverse at y = cy, east -> west
            #   (with dir=180 deg the gust pushes -x: downwind leg, no lateral
            #   correction), one gentle z arch 1.6 -> 2.0 -> 1.5 -> 1.7 so the
            #   vertical channel is exercised too.
            # v15.1: ANCHOR-DIAGONAL traverse (SW -> NE), UIFM-SLAC-style
            # straight run. 1.2 m inset from the hard boundary keeps the
            # 11.5 m/s modulated gust push inside the hull; the gentle z
            # arch still exercises the vertical channel.
            ins = 1.2
            dx0, dy0 = x0 + ins, y0 + ins        # SW start
            dx1, dy1 = x1 - ins, y1 - ins        # NE end
            mag = (1.00, 0.25, 0.85)
            nwp = 26
            wpath = []
            for k in range(nwp + 1):
                s = k / nwp                      # 0 = SW start, 1 = NE end
                zw = 1.7 + 0.3 * _m.sin(2 * _m.pi * s) - 0.1 * s
                wpath.append((dx0 + s * (dx1 - dx0),
                              dy0 + s * (dy1 - dy0), zw))
            _dotted_path("wind3d", wpath, mag)
            _cube("wind_startpuck", (dx0, dy0, wpath[0][2]),
                  (0.11, 0.11, 0.11), (1.0, 1.0, 1.0))   # white = START (SW)
            _yaw = _m.degrees(_m.atan2(dy1 - dy0, dx1 - dx0))   # 45 deg
            for kf in (0.25, 0.5, 0.75):
                q = wpath[int(kf * nwp)]
                _chevron(f"winddir_{int(kf * 100)}", q, _yaw, mag)

            # ②b waypoint-course guide (amber), drawn ALONGSIDE the diagonal
            # so the pilot can try both and keep the better session. Vertex
            # sequence mirrors the scripted waypoint pattern: an open zig-zag
            # visiting 4 corners once (no re-lap), flat z = 1.5 like the
            # heldout waypoint row.
            amber = (1.0, 0.72, 0.10)
            wpz = 1.5
            verts = [(x0 + ins, y0 + ins), (x1 - ins, y0 + ins),
                     (x1 - ins, y1 - ins), (x0 + ins, y1 - ins)]
            wq = []
            for a_, b_ in zip(verts[:-1], verts[1:]):
                for k in range(14):
                    s = k / 14.0
                    wq.append((a_[0] + s * (b_[0] - a_[0]),
                               a_[1] + s * (b_[1] - a_[1]), wpz))
            wq.append((*verts[-1], wpz))
            _dotted_path("wpcourse3d", wq, amber)
            for j, (a_, b_) in enumerate(zip(verts[:-1], verts[1:])):
                mx, my = 0.5 * (a_[0] + b_[0]), 0.5 * (a_[1] + b_[1])
                yawj = _m.degrees(_m.atan2(b_[1] - a_[1], b_[0] - a_[0]))
                _chevron(f"wpdir_{j}", (mx, my, wpz), yawj, amber)

            # ── tilted overview camera ──
            import math as _math
            tilt = float(_os.environ.get("MANUAL_CAM_TILT", "42"))
            hcam = float(_os.environ.get("MANUAL_CAM_H", "13.5"))
            dback = _math.tan(_math.radians(tilt)) * (hcam - 1.0)
            cam = UsdGeom.Camera.Define(stage, f"{root}/OverviewCam")
            xf = UsdGeom.Xformable(cam.GetPrim())
            xf.ClearXformOpOrder()
            xf.AddTranslateOp().Set(Gf.Vec3d(cx, cy - dback, hcam))
            xf.AddRotateXOp().Set(tilt)
            try:
                from omni.kit.viewport.utility import get_active_viewport
                vp = get_active_viewport()
                if vp is not None:
                    vp.camera_path = f"{root}/OverviewCam"
            except Exception as e:
                carb.log_warn(f"[manual-aids] camera switch failed ({e}); pick "
                              f"{root}/OverviewCam in the viewport menu")
            carb.log_warn(
                f"[manual-aids] anchor square {x0:g}-{x1:g} m | cyan rising "
                f"helix r={rhx:g} m about ({cx0:g},{cy0:g}) z 0.5->2.5 | "
                f"magenta diagonal ({dx0:g},{dy0:g})->({dx1:g},{dy1:g}) | "
                f"amber waypoint course inset {ins:g} m z={wpz:g} | "
                f"cam tilt {tilt:g} deg h={hcam:g}")
        except Exception as e:
            carb.log_warn(f"[manual-aids] skipped: {e}")

    def _setup_body_view(self):
        try:
            self.body_view = RigidPrimView(
                prim_paths_expr="/World/quadrotor/body", name="body_view")
            self.world.scene.add(self.body_view)
            self.body_view.initialize()
            try:
                self._inertia_nom = np.array(self.body_view.get_inertias())
            except Exception:
                self._inertia_nom = None
        except Exception as e:
            carb.log_error(f"body_view init failed: {e}")
            self._inertia_nom = None

    # ---------------- Q250 정합 (rhukf run_sim.py 검증본 이식) ----------------

    def _rotor_compensation(self):
        """로터 4개(별개 강체)의 질량·관성 기여를 계산한다.
        calibration.json 의 drone 블록은 **총 비행질량/총 관성**(로터 포함)
        이므로, body 에는 (총목표 − 로터기여) 를 써야 총합이 맞는다.
        관성은 body COM 기준 평행축 정리로 로터 기여를 빼준다.
        반환: (Σm_rotor, I_contrib[3])"""
        try:
            if self.rotor_view is None:
                self.rotor_view = RigidPrimView(
                    prim_paths_expr="/World/quadrotor/rotor[0-3]",
                    name="calib_rotors")
                self.world.scene.add(self.rotor_view)
                self.rotor_view.initialize()
            rm = np.asarray(self.rotor_view.get_masses(), dtype=float).ravel()
            ri = np.asarray(self.rotor_view.get_inertias(),
                            dtype=float).reshape(len(rm), 9)
            rp, _ = self.rotor_view.get_world_poses()
            bp, _ = self.body_view.get_world_poses()
            rel = np.asarray(rp, dtype=float).reshape(len(rm), 3) - \
                np.asarray(bp, dtype=float).reshape(3)
            I = ri[:, [0, 4, 8]].sum(axis=0)           # 로터 자체 관성(작음)
            for i in range(len(rm)):
                x, y, z = rel[i]
                I = I + rm[i] * np.array(
                    [y * y + z * z, x * x + z * z, x * x + y * y])  # 평행축
            # 로터 중심(바디 원점 기준) — COM 정합에 쓴다
            self._rotor_centroid = rel.mean(axis=0)
            return float(rm.sum()), I
        except Exception as e:
            carb.log_error(f"[MASS] 로터 기여 계산 실패(보정 없이 진행): {e}")
            return 0.0, np.zeros(3)

    def _apply_body_calib(self, tag=''):
        """물리 바디의 질량/관성을 calibration.json(drone)에 강제 정렬.

        Iris USD 기본값은 body 1.5 kg + rotor 0.1186 kg = 1.6186 kg.
        목표는 총 비행질량 1.340 kg (실기 저울 실측) — body 에
        (총목표 − 로터기여) 를 써서 총합을 일치시킨다. USD 어트리뷰트와
        PhysX 뷰 양쪽에 쓰고 읽어서 확인한다. (v19 의 '+0.835 N 상시
        수직 잔차' 버그 — body 만 1.372 로 쓰고 로터가 덤으로 얹힘 — 도
        이걸로 해소된다.)"""
        d = self.calib.get('drone')
        if not d:
            carb.log_warn(f"[MASS]{tag} calibration.json 에 drone 블록 없음 — 생략")
            return
        m_tot = float(d['mass'])
        I_tot = np.array([float(d['Ixx']), float(d['Iyy']), float(d['Izz'])])
        path = '/World/quadrotor/body'

        m_r, I_r = self._rotor_compensation()
        m_body = m_tot - m_r
        I_body = I_tot - I_r
        if m_body <= 0.0 or np.any(I_body <= 0.0):
            carb.log_error(f"[MASS] 로터 보정 후 값이 비물리적 "
                           f"(m_body={m_body:.4f}, I_body={I_body}) → 보정 생략")
            m_body, I_body = m_tot, I_tot
            m_r, I_r = 0.0, np.zeros(3)

        # (1) USD 어트리뷰트 (리셋/재파싱 후에도 유지되는 소스)
        try:
            prim = self.stage.GetPrimAtPath(path)
            mass_api = (UsdPhysics.MassAPI(prim)
                        if prim.HasAPI(UsdPhysics.MassAPI)
                        else UsdPhysics.MassAPI.Apply(prim))
            mass_api.CreateMassAttr().Set(float(m_body))
            mass_api.CreateDiagonalInertiaAttr().Set(
                Gf.Vec3f(*[float(v) for v in I_body]))
            self._apply_com_align(mass_api, tag, m_body / m_tot)
        except Exception as e:
            carb.log_error(f"[MASS] USD 어트리뷰트 설정 실패: {e}")

        # (2) PhysX 런타임 뷰 (이미 파싱된 바디에 즉시 반영)
        if self.body_view is not None:
            try:
                self.body_view.set_masses(
                    np.array([m_body], dtype=np.float32))
                self.body_view.set_inertias(np.array(
                    [I_body[0], 0, 0, 0, I_body[1], 0, 0, 0, I_body[2]],
                    dtype=np.float32).reshape(1, 1, 9))
            except Exception as e:
                carb.log_error(f"[MASS] PhysX 뷰 설정 실패: {e}")

        # (3) _set_mass(페이로드 주입)의 기준값 갱신
        self._rotor_mass = m_r
        self._inertia_nom = np.array(
            [I_body[0], 0, 0, 0, I_body[1], 0, 0, 0, I_body[2]])

        # (4) 읽어서 확인 — '실효 총합' 기준
        try:
            rb_m = float(np.asarray(self.body_view.get_masses()).ravel()[0])
            rb_I = np.asarray(
                self.body_view.get_inertias()).ravel()[[0, 4, 8]]
            eff_m = rb_m + m_r
            eff_I = rb_I + I_r
            ok = abs(eff_m - m_tot) < 1e-3 and \
                np.all(np.abs(eff_I - I_tot) < 1e-5)
            lvl = carb.log_warn if ok else carb.log_error
            lvl(f"[MASS]{tag} {'OK' if ok else 'MISMATCH'} "
                f"body={rb_m:.6f}kg +rotor={m_r:.6f}kg = 총{eff_m:.6f}kg "
                f"(목표 {m_tot:.6f})  I 총=({eff_I[0]:.6f},{eff_I[1]:.6f},"
                f"{eff_I[2]:.6f}) 목표=({I_tot[0]:.6f},{I_tot[1]:.6f},"
                f"{I_tot[2]:.6f})")
        except Exception as e:
            carb.log_error(f"[MASS] readback 실패: {e}")

    def _apply_com_align(self, mass_api, tag='', mass_frac=1.0):
        """추력-토크 결합 K 를 실기와 같게 — 바디 COM 이동 (SIM_ALIGNMENT §1).

        τ = r̄ × F, r̄ = 로터중심 − COM → K_roll = −ȳ, K_pitch = +x̄.
        ⚠ 좌표계: 로터중심 c 는 바디 FLU, 유도는 FRD (FRD y = −FLU y)
          → COM_FLU = (c_x − K_pitch, c_y − K_roll, c_z)  (부호 실측 확인됨)
        ⚠ 로터 질량희석: 로터가 별개 강체라 시스템 COM 은 mass_frac(≈0.911)
          만큼만 움직임 → 목표를 mass_frac 으로 나눠 과보정.
        env COM_ALIGN=0 이면 건너뜀."""
        if os.environ.get('COM_ALIGN', '1') == '0':
            return
        K = self.calib.get('torque_thrust_coupling')
        c = getattr(self, '_rotor_centroid', None)
        if not K or c is None:
            carb.log_warn(f"[COM]{tag} 건너뜀 (K={bool(K)}, "
                          f"centroid={c is not None})")
            return
        f = max(float(mass_frac), 1e-3)
        com = np.array([c[0] - float(K[1]) / f,
                        c[1] - float(K[0]) / f, c[2]], dtype=float)
        try:
            mass_api.CreateCenterOfMassAttr().Set(
                Gf.Vec3f(*[float(v) for v in com]))
        except Exception as e:
            carb.log_error(f"[COM]{tag} USD 설정 실패: {e}")
        # USD 만으로는 이미 파싱된 바디에 안 먹는다 — PhysX 뷰에도 써야 함.
        # set_coms 는 (M,1,3)/(M,1,4) 형상 + wxyz identity (v19 실측 함정)
        rb = None
        try:
            if self.body_view is not None:
                self.body_view.set_coms(
                    com.astype(np.float32).reshape(1, 1, 3),
                    np.array([[[1.0, 0.0, 0.0, 0.0]]], dtype=np.float32))
                rb = np.asarray(self.body_view.get_coms()[0]).ravel()[:3]
        except Exception as e:
            carb.log_error(f"[COM]{tag} PhysX 뷰 설정 실패: {e}")
        self._com_base = com          # 페이로드 com_offset 의 기준점
        carb.log_warn(
            f"[COM]{tag} 로터중심=({c[0]:+.5f},{c[1]:+.5f},{c[2]:+.5f}) → "
            f"COM=({com[0]:+.5f},{com[1]:+.5f},{com[2]:+.5f}) m  "
            f"목표 K=({K[0]:+.5f},{K[1]:+.5f}) N·m/N  희석보정 /{f:.3f}"
            + (f"  readback=({rb[0]:+.5f},{rb[1]:+.5f},{rb[2]:+.5f})"
               if rb is not None else "  ⚠ readback 없음"))

    def _install_motor_lag(self, tau_up, tau_down=None):
        """로터 명령에 1차 지연 (실기 ESC+모터 τ≈23 ms 모사). Pegasus 의
        QuadraticThrustCurve 는 명령을 즉시 적용(무지연)하므로, thrusters 의
        set_input_reference/update 를 감싸 로터별 비대칭 1차 지연을 넣는다.
        MOTOR_TAU=0.014 → sim 오토튠 a2 0.663 (실기 0.67, 1% 이내 검증).
        둘 다 <=0 이면 비활성 (MOTOR_TAU=0 으로 끔)."""
        tau_up = float(tau_up or 0.0)
        tau_down = float(tau_up if tau_down is None else (tau_down or 0.0))
        if tau_up <= 0.0 and tau_down <= 0.0:
            self._motor_tau = 0.0
            return
        if tau_up <= 0.0:
            tau_up = tau_down
        if tau_down <= 0.0:
            tau_down = tau_up

        tc = self.vehicle._thrusters
        n = len(tc._input_reference)
        tc._raw_ref = list(tc._input_reference)
        tc._lag_state = np.asarray(tc._input_reference, dtype=float).copy()
        _orig_update = tc.update

        def _set_ref(ref):
            tc._raw_ref = list(ref)

        def _update(state, dt):
            raw = np.asarray(tc._raw_ref, dtype=float)
            st = tc._lag_state
            # 로터별 상승/하강 판정 → 서로 다른 시상수
            tau = np.where(raw >= st, tau_up, tau_down)
            a = dt / (tau + dt)                  # 1차 이산화
            st += a * (raw - st)
            tc._input_reference = list(st)
            return _orig_update(state, dt)

        tc.set_input_reference = _set_ref
        tc.update = _update
        self._motor_tau = tau_up
        _sym = '대칭' if abs(tau_up - tau_down) < 1e-12 else '비대칭'
        carb.log_warn(f"[MOTOR] 1차 지연 활성({_sym}) "
                      f"τ_up={tau_up * 1e3:.1f}ms τ_down={tau_down * 1e3:.1f}ms "
                      f"(로터 {n}개)")

    def _set_mass(self, m, com=None, inertia_scale=None):
        """TRUE payload injection (scenario 'mass_step'); PX4 keeps believing
        the nominal airframe — the model mismatch we want.

        A payload is not attached at the centre of mass, so besides the scalar
        mass we shift the CoM and grow the inertia tensor. The offset CoM makes
        the thrust vector produce a parasitic torque, which the attitude loop
        must fight — this is what puts REAL model error on x and y as well,
        instead of the artificial z-only disturbance a mass-only change gives.

        Q250 정합(2026-08-20) 이후의 규약:
          * m = 목표 **총 비행질량**(로터 포함). body 에는 m − Σm_rotor 를
            쓴다 (_apply_body_calib 과 일관 — v19 는 body 에 총질량을 써서
            로터가 덤으로 얹혔었다: 실비행 1.49 kg ≠ 모델 1.372).
          * com = **base COM(coupling 정합점)에 더할 오프셋**. None 이면
            COM 은 건드리지 않는다 (base 유지).
          * inertia_scale = calib 된 body 관성(_inertia_nom) 기준 배율.
        """
        try:
            if not self.body_view:
                return
            body_m = float(m) - self._rotor_mass
            if body_m <= 0.0:
                carb.log_error(f"_set_mass: body 질량 비물리적 ({body_m:.3f})")
                return
            self.body_view.set_masses(np.array([body_m], dtype=np.float32))
            if com is not None:
                # Isaac's RigidPrimView wants (M, 1, 3) / (M, 1, 4) here, NOT
                # (M, 3) / (M, 4): rigid_prim.py:1310 does
                # `orientations[:, :, [1, 2, 3, 0]]`, which on a 2-D array
                # raises "too many indices for array". That exception was
                # swallowed by the except below -- and because set_coms runs
                # BEFORE set_inertias, both the CoM shift AND the inertia
                # growth were skipped. v13..v17 mass_step trajectories are
                # therefore a SCALAR MASS CHANGE ONLY; the parasitic torque
                # from the offset CoM that this docstring describes never
                # existed in the data.
                #
                # The quaternion is wxyz (the API converts wxyz -> xyzw on the
                # line above), so identity is [1, 0, 0, 0]. The old literal
                # [0, 0, 0, 1] would have been a 180 deg yaw of the CoM frame.
                # Q250 정합: 오프셋은 base COM(coupling 정합점)에 가산.
                com_tgt = self._com_base + np.asarray(com, dtype=float)
                self.body_view.set_coms(
                    com_tgt.astype(np.float32).reshape(1, 1, 3),
                    np.array([[[1.0, 0.0, 0.0, 0.0]]], dtype=np.float32))
            if inertia_scale is not None and self._inertia_nom is not None:
                # Same asymmetry: get_inertias() -> (M, 9), set_inertias()
                # wants (M, 1, 9).
                self.body_view.set_inertias(
                    (self._inertia_nom * float(inertia_scale))
                    .astype(np.float32).reshape(1, 1, 9))
        except Exception as e:
            carb.log_error(f"payload injection failed: {e}")

    def _inertia_scale(self, delta, com_offset):
        """Inertia growth from attaching a payload, by the parallel-axis theorem.

        The call site used to pass `1.0 + delta`, which is not a physical
        quantity -- it just reused the mass ratio. That line had never actually
        run (set_coms raised first and the except swallowed it), so nothing in
        v13..v17 depended on it. The moment it started working it flew the
        vehicle into the ground: delta 0.83 asks for a 1.83x inertia while the
        geometry only supports 1.18x, and a 4.6x-too-sluggish attitude loop
        cannot hold the payload transient (measured: crash at t=24.6 s,
        alt 0.14 m, on the first mass trajectory).

        `com_offset` is the resulting SHIFT of the combined centre of mass, so
        the payload itself hangs further out:

            r = com_offset * (1 + delta) / delta          [payload lever arm]
            dI = m_payload * (r - com_offset)^2 + m_body * com_offset^2

        Returned as a scalar multiplier on the whole tensor. That is still an
        approximation -- an offset along +x adds to Iyy and Izz but not Ixx --
        but it is the right ORDER, which `1 + delta` was not. The scalar form
        is what set_inertias() takes here, and the CoM shift already supplies
        the axis-dependent part of the disturbance through its torque.
        """
        delta = float(delta)
        d = abs(float(com_offset))
        if delta <= 1e-9 or d <= 1e-9 or self._inertia_nom is None:
            return 1.0
        I_nom = float(np.asarray(self._inertia_nom).reshape(-1)[0])   # Ixx
        if I_nom <= 0.0:
            return 1.0
        m_p = self.mass_nominal * delta
        r = d * (1.0 + delta) / delta
        dI = m_p * (r - d) ** 2 + self.mass_nominal * d ** 2
        return 1.0 + dI / I_nom

    def _apply_pickup_impulse(self, m, t_traj):
        """Momentum transfer at payload coupling — the 'sudden attachment' the
        scenario dict has always described.

        scenario.py / pilot.py have always emitted impulse_z / impulse_xy /
        impulse_dir, and the Tier-0 generator applies them (rlenv/synth.py:
        s[5] -= impulse_z ; s[3:5] += impulse_xy * [cos,sin]). The Isaac path
        never did, so the payload arrived as a pure mass step: the vehicle
        still sagged (-4.05 m/s^2, -0.82 m/s within 0.30 s, measured) but the
        onset built over ~0.3 s instead of landing in one step.

        Measured consequence of the omission: with the attitude-innovation wrap
        fixed, the payload's adapted-horizon response collapsed to a 1.32-count
        drop (wind: 3.46) -- i.e. most of what looked like a payload response
        was the yaw-wrap artefact, not the payload.

        Applied to /body only. The rotors are joint-attached and PhysX carries
        them along through the articulation. [VERIFY-IN-SIM] confirm the joints
        do not ring on the step.
        """
        iz = float(m.get("impulse_z", 0.0))
        ixy = float(m.get("impulse_xy", 0.0))
        idir = float(m.get("impulse_dir", 0.0))
        if (abs(iz) < 1e-9 and abs(ixy) < 1e-9) or self.body_view is None:
            return
        try:
            v = np.array(self.body_view.get_linear_velocities(),
                         dtype=np.float32).reshape(1, 3)
            v[0, 0] += ixy * np.cos(idir)
            v[0, 1] += ixy * np.sin(idir)
            v[0, 2] -= iz                      # payload pulls the vehicle DOWN
            self.body_view.set_linear_velocities(v)
            carb.log_warn(
                f"[MASS] ⚡ IMPULSE vz -{iz:.2f}, vxy {ixy:.2f} m/s "
                f"@ {np.degrees(idir):.0f}° (t={t_traj:.1f}s)")
        except Exception as e:
            carb.log_error(f"pickup impulse failed: {e}")

    def _do_reset(self):
        self._set_mass(self.mass_nominal, com=[0.0, 0.0, 0.0], inertia_scale=1.0)
        self.mass_applied = False
        self._payloads.clear()
        self._manual_impacts.clear()
        self._impact_force_now = np.zeros(3)
        self.world.reset()
        self.needs_reset = False
        self.sim_time = 0.0
        carb.log_warn("[datagen] world reset")

    # ---------------- main loop ----------------
    def run(self):
        self.timeline.play()
        speed = max(0.1, float(self.args.speed))
        wall_start = time.time()
        step = 0
        physics_hz = int(1.0 / self.physics_dt)
        render_interval = max(1, physics_hz // 60)

        while simulation_app.is_running() and not self.stop_sim:
            if self.needs_reset:
                self._do_reset()
                wall_start = time.time()
                step = 0
                continue

            t_traj = self.sim_time - self.traj_t0 if self.logger.active else 0.0

            # scenario-driven TRUE mass
            m_true = self.mass_nominal
            sc = self.scenario or {}
            if sc.get("mass") and self.logger.active:
                _m = sc["mass"]
                _end = _m["onset_s"] + _m.get("duration_s", 1e9)   # legacy: to end
                _in_win = _m["onset_s"] <= t_traj <= _end
                if _in_win:
                    m_true = self.mass_nominal * (1.0 + _m["delta"])
                    # 슬링 화물의 장력 맥동: mass_mod_amp > 0 이면 창 안에서
                    # 유효 질량이 주기적으로 변한다. 상수 계단 외란은 오차가
                    # 고원처럼 평평해져 필터 간 차이가 "높이"로만 나타나는데,
                    # 시변 성분이 있으면 메모리 길이에 따라 추종/억제가 갈린다.
                    _ma = float(_m.get("mod_amp", 0.0))
                    _mp = float(_m.get("mod_period", 4.0))
                    if _ma > 0.0:
                        # 변조는 페이로드 성분에만 건다. 전체 질량에 곱하면
                        # 골에서 기체 자체 질량(1.372 kg)까지 내려가 "짐이
                        # 사라지는" 비물리적 구간이 생긴다 -- 슬링 화물은
                        # 장력이 출렁여도 짐은 그대로다.
                        _ph = 2.0 * np.pi * (t_traj - _m["onset_s"]) / max(_mp, 1e-3)
                        _mp_load = self.mass_nominal * _m["delta"]
                        m_true = self.mass_nominal + _mp_load * (
                            1.0 + _ma * np.sin(_ph))
                    if not self.mass_applied:
                        _off = float(_m.get("com_offset", 0.0))
                        _dir = float(_m.get("com_dir", 0.0))
                        _com = [_off * np.cos(_dir), _off * np.sin(_dir), 0.0]
                        self._set_mass(m_true, com=_com,
                                       inertia_scale=self._inertia_scale(
                                           _m["delta"], _off))
                        self._apply_pickup_impulse(_m, t_traj)
                        self.mass_applied = True
                        self._mass_mod_next = t_traj
                        carb.log_warn(
                            f"[MASS] 🔴 PICKUP {self.mass_nominal:.3f} → "
                            f"{m_true:.3f} kg (+{100 * _m['delta']:.0f}%) "
                            f"com {_off:.3f} m, I x{self._inertia_scale(_m['delta'], _off):.3f} "
                            f"@ t={t_traj:.1f}s — PX4는 nominal 신뢰 (실물리 payload)")
                    elif _ma > 0.0 and t_traj >= getattr(self, "_mass_mod_next", 1e9):
                        # 0.1 s 마다 유효 질량만 갱신 (CoM·관성은 그대로)
                        self._set_mass(m_true)
                        self._mass_mod_next = t_traj + 0.1
                elif self.mass_applied and t_traj > _end:
                    self._set_mass(self.mass_nominal, com=[0.0, 0.0, 0.0],
                                   inertia_scale=1.0)
                    self.mass_applied = False
                    carb.log_warn(
                        f"[MASS] 🟢 RELEASE → {self.mass_nominal:.3f} kg "
                        f"@ t={t_traj:.1f}s (창 {_m['onset_s']:.1f}"
                        f"~{_end:.1f}s 종료)")

            # scenario-driven cumulative payload blocks (payload_multi):
            # 부착 시각이 지나면 블록을 누적 — release 없음, 궤적 끝까지 유지
            if self.logger.active:
                for _ev in sc.get("payload_events", []):
                    if not _ev.get("_applied") and t_traj >= _ev["start_s"]:
                        _ev["_applied"] = True
                        _mb = float(_ev["mass"])
                        self._payloads.append(
                            {"mass": _mb, "type": self._payload_type_of(_mb)})
                        self._payload_last.update(
                            type=self._payload_type_of(_mb), code=1, t=t_traj)
                        self._payload_last["cmds"] += 1
                        self._apply_total_payload(attach_mass=_mb)
            m_true += sum(p["mass"] for p in self._payloads)

            # scenario-driven wind drag force + horizontal impact — 한 번의
            # apply_forces 로 합산 인가 (같은 스텝 중복 호출 의미 회피)
            w_vel, w_force = self.wind.get(t_traj, self.physics_dt)
            f_imp = self._impact_force_at(t_traj)
            self._impact_force_now = f_imp
            f_ext = w_force + f_imp
            if self.body_view is not None and np.any(f_ext):
                self.body_view.apply_forces(
                    np.array([f_ext], dtype=np.float32), is_global=True)

            # ── 상태 로그 (2 sim-s 주기, run_sim.py [RTF] 계승):
            #    달성 배속 + 활성 바람 세기·항력을 함께 — "실제로 돌고 있고
            #    외란이 실제로 인가되고 있음"을 콘솔에서 확인 가능하게.
            if step % (physics_hz * 2) == 0:
                _now = time.time()
                if not hasattr(self, "_rtf_t0"):
                    self._rtf_t0, self._rtf_s0 = _now, self.sim_time
                else:
                    _dw = _now - self._rtf_t0
                    _ds = self.sim_time - self._rtf_s0
                    if _dw > 0.5:
                        _rtf = _ds / _dw
                        _lag = "" if _rtf >= 0.95 * speed else "  ← compute 한계"
                        _wv = float(np.linalg.norm(w_vel))
                        _wtxt = (f" │ 💨 wind {_wv:.1f} m/s, "
                                 f"drag {float(np.linalg.norm(w_force)):.2f} N"
                                 if self.logger.active and _wv > 0.5 else "")
                        _log = ("REC" if self.logger.active else "idle")
                        print(f"[RTF] {_rtf:.2f}x/{speed:.1f}x "
                              f"(sim={self.sim_time:.0f}s, {_log}){_wtxt}{_lag}",
                              flush=True)
                    self._rtf_t0, self._rtf_s0 = _now, self.sim_time

            do_render = (not self.args.headless) and (step % render_interval == 0)
            self.world.step(render=do_render)
            self.sim_time += self.physics_dt
            step += 1

            # ── 50 Hz: GT publish + dataset row ──
            if step % self.log_every == 0:
                st = self.vehicle.state
                # Pegasus state: position ENU, attitude quat [x,y,z,w],
                # linear_velocity world-ENU, angular_velocity body-FLU
                # eta = [roll, pitch, yaw] (ZYX) to match filter/uav_model.py
                eul = Rotation.from_quat(st.attitude).as_euler("ZYX")   # [yaw,pitch,roll]
                eta = np.array([eul[2], eul[1], eul[0]])
                gt12 = np.concatenate([st.position, st.linear_velocity,
                                       eta, st.angular_velocity])
                u_phys = to_physical_u(self.cmd_thrust, self.cmd_torque, self.calib)
                self.logger.log(t_traj, u_phys, gt12, m_true, w_vel)

                msg = Odometry()
                msg.header.stamp = self.ros_node.get_clock().now().to_msg()
                msg.header.frame_id = "world"
                msg.pose.pose.position.x = float(st.position[0])
                msg.pose.pose.position.y = float(st.position[1])
                msg.pose.pose.position.z = float(st.position[2])
                msg.pose.pose.orientation.x = float(st.attitude[0])
                msg.pose.pose.orientation.y = float(st.attitude[1])
                msg.pose.pose.orientation.z = float(st.attitude[2])
                msg.pose.pose.orientation.w = float(st.attitude[3])
                msg.twist.twist.linear.x = float(st.linear_velocity[0])
                msg.twist.twist.linear.y = float(st.linear_velocity[1])
                msg.twist.twist.linear.z = float(st.linear_velocity[2])
                self.gt_pub.publish(msg)
                self._publish_truth(w_vel, w_force, m_true)

            rclpy.spin_once(self.ros_node, timeout_sec=0.0)

            # real-time pacing (headless has no render throttle; protects
            # PX4 lockstep — same mechanism as the user's run_sim.py)
            target_wall = wall_start + self.sim_time / speed
            now = time.time()
            if now < target_wall:
                time.sleep(target_wall - now)

        carb.log_warn("[datagen] shutting down")
        self.timeline.stop()
        simulation_app.close()


def main():
    app = DatagenApp(_pre_args)
    app.run()


if __name__ == "__main__":
    main()
