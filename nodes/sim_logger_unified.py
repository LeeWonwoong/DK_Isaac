#!/usr/bin/env python3
"""
nodes/sim_logger_unified.py — .mat 로거 (woong sim_logger_unified 이식 + 확장)

woong(가제보) 판에서 유지한 것
------------------------------
* 지정 토픽이 없거나 미수신이어도 로깅 계속, NaN/Inf/길이불일치 → 0 저장
* 토픽 O/X 상태를 최초 1회 + 안정적 변화 시에만 출력
* 저장 스키마(saved_* 행렬, 채널×N) 및 파일명 YYMMDD_HHMMSS_sim_data.mat
* Enter → 저장 후 종료 (수동 모드)

Isaac 판에서 바뀐 것
--------------------
* 샘플 클럭: 기본이 **/gt/odometry 카운트**(= 0.02 sim-s/메시지)라서
  배속(RTF≠1) 자동 수집에서도 시간축이 sim 시간과 정확히 일치한다.
  가제보/실기처럼 gt 가 없으면 SIM_LOG_CLOCK=wall 로 벽시계 타이머 사용.
* 자동 모드(SIM_LOG_AUTO=1): commander 의 /datagen/scenario·/datagen/control
  을 구독, "start_log"→ 기록 시작, "stop_save"→ 궤적별 .mat 저장,
  "shutdown"→ 종료. 오프보드 자동 수집(launch_collect.sh)이 사용.
* 추가 채널: saved_gt(9, ENU 참값), saved_wind(6, [v(3),F_drag(3)]),
  saved_uwb_true(4), saved_dist(5, [F_ext(3), m_true, Δm] — d_k 참값).
* offboard heartbeat 기본 **OFF** (woong 은 ON): 자동 수집에선 commander 가
  offboard 모드를 발행하므로 로거가 또 내면 모드 플래그가 충돌한다.
  단독 오프보드 테스트에서만 SIM_LOG_PUBLISH_OFFBOARD=1 로 켤 것.
* PX4 네임스페이스 자동 탐지 (SIM_LOG_PX4_NS 로 고정 가능).

저장 배열
---------
saved_t 1×N | saved_gps 3×N | saved_mode 5×N | saved_odom 9×N | saved_u 4×N
saved_imu 7×N | saved_local 11×N | saved_uwb 4×N | saved_uwb_true 4×N
saved_force_truth 3×N | saved_payload 12×N | saved_gt 9×N | saved_wind 6×N
saved_dist 5×N | dt 1×1 | anchors 4×3 | scenario_json (문자열)

실행:
  python3 nodes/sim_logger_unified.py                # 수동 (Enter 저장)
  SIM_LOG_AUTO=1 python3 nodes/sim_logger_unified.py # 자동 (commander 구동)
"""
import datetime
import json
import math
import os
import sys
import threading
import time
from typing import Dict, Iterable, Optional

import numpy as np
import rclpy
from px4_msgs.msg import (
    ManualControlSetpoint,
    OffboardControlMode,
    SensorCombined,
    SensorGps,
    VehicleLocalPosition,
    VehicleOdometry,
)
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from scipy.io import savemat
from std_msgs.msg import Float32MultiArray, String
from nav_msgs.msg import Odometry

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from config import Config                                  # noqa: E402

GT_DT = 0.02          # /gt/odometry 1개 = 0.02 sim-s (엔진 50 Hz)

DATA_DIMS: Dict[str, int] = {
    "gps": 3, "mode": 5, "odom": 9, "u": 4, "imu": 7, "local": 11,
    "uwb": 4, "uwb_true": 4, "force": 3, "payload": 12,
    "gt": 9, "wind": 6, "dist": 5,
}

TOPIC_LABELS: Dict[str, str] = {
    "gps": "GPS", "mode": "MODE", "odom": "ODOM", "u": "CONTROL",
    "imu": "IMU", "local": "LOCAL", "uwb": "UWB", "uwb_true": "UWB_T",
    "force": "FORCE", "payload": "PAYLOAD", "gt": "GT", "wind": "WIND",
    "dist": "DIST",
}


def quat_to_euler_rpy(qw, qx, qy, qz):
    """Quaternion [w,x,y,z] → roll, pitch, yaw (woong 판과 동일)."""
    values = np.asarray([qw, qx, qy, qz], dtype=float)
    if not np.all(np.isfinite(values)):
        return 0.0, 0.0, 0.0
    norm = float(np.linalg.norm(values))
    if norm <= 1.0e-12:
        return 0.0, 0.0, 0.0
    qw, qx, qy, qz = values / norm
    sinr_cosp = 2.0 * (qw * qx + qy * qz)
    cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.atan2(sinr_cosp, cosr_cosp)
    sinp = 2.0 * (qw * qy - qz * qx)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 \
        else math.asin(sinp)
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


def as_fixed_vector(values: Iterable[float], dim: int) -> Optional[np.ndarray]:
    """길이·유한성 검증 후 고정 차원 벡터; 불량이면 None (woong 판과 동일)."""
    try:
        arr = np.asarray(list(values), dtype=float).reshape(-1)
    except Exception:
        return None
    if arr.shape[0] != dim or not np.all(np.isfinite(arr)):
        return None
    return arr


def to_matrix(buffer, dimension: int) -> np.ndarray:
    if not buffer:
        return np.zeros((dimension, 0), dtype=float)
    return np.asarray(buffer, dtype=float).T.reshape(dimension, -1)


def env_flag(name: str, default: str) -> bool:
    return os.environ.get(name, default).strip().lower() in \
        ("1", "true", "yes", "on")


class SimLoggerUnified(Node):
    def __init__(self):
        super().__init__("sim_logger_unified")

        self.auto_mode = env_flag("SIM_LOG_AUTO", "0")
        self.clock_mode = os.environ.get("SIM_LOG_CLOCK", "gt").strip().lower()
        self.dt = float(os.environ.get("SIM_LOG_DT", "0.02"))
        self.stale_timeout_sec = 2.0

        default_dir = os.path.join(
            os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
            "data_mat")
        self.save_dir = os.path.abspath(
            os.environ.get("SIM_LOG_SAVE_DIR", default_dir))
        os.makedirs(self.save_dir, exist_ok=True)

        # 기본 OFF (woong 은 ON — 헤더 설명 참고)
        self.publish_offboard_heartbeat = env_flag("SIM_LOG_PUBLISH_OFFBOARD", "0")
        self.enable_gps_subscription = env_flag("SIM_LOG_ENABLE_GPS", "0")
        self.enable_local_subscription = env_flag("SIM_LOG_ENABLE_LOCAL", "0")

        self.data_lock = threading.Lock()
        self.save_lock = threading.Lock()

        self.latest: Dict[str, np.ndarray] = {
            k: np.zeros(d, dtype=float) for k, d in DATA_DIMS.items()}
        self.last_valid_time: Dict[str, Optional[float]] = {
            k: None for k in DATA_DIMS}
        self.last_message_valid: Dict[str, bool] = {k: False for k in DATA_DIMS}

        self.saved = {k: [] for k in DATA_DIMS}
        self.saved_t = []
        self.sample_cnt = 0
        self.gt_count = 0
        self.stop_requested = False
        self.t0_monotonic = time.monotonic()

        # 자동 모드 상태
        self.recording = not self.auto_mode     # 수동: 즉시 기록 시작
        self.scenario_json = "{}"
        self.traj_id = 0
        self.split = "manual"
        self.files_saved = 0

        self.last_reported_status = None
        self.pending_status = None
        self.pending_status_count = 0
        self.status_confirm_checks = 2

        qos_px4 = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST, depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE)

        ns = self._resolve_ns(os.environ.get("SIM_LOG_PX4_NS", "auto"))

        # ── PX4 출력 토픽 ──
        if self.enable_gps_subscription:
            self.create_subscription(
                SensorGps, f"{ns}/fmu/out/vehicle_gps_position",
                self.cb_gps, qos_px4)
        self.create_subscription(
            VehicleOdometry, f"{ns}/fmu/out/vehicle_odometry",
            self.cb_odom, qos_px4)
        self.create_subscription(
            ManualControlSetpoint, f"{ns}/fmu/out/manual_control_setpoint",
            self.cb_u, qos_px4)
        self.create_subscription(
            SensorCombined, f"{ns}/fmu/out/sensor_combined",
            self.cb_imu, qos_px4)
        if self.enable_local_subscription:
            self.create_subscription(
                VehicleLocalPosition, f"{ns}/fmu/out/vehicle_local_position",
                self.cb_local, qos_px4)
        # commander(자동)나 이 노드(heartbeat ON)가 내는 offboard 모드 기록
        self.create_subscription(
            OffboardControlMode, f"{ns}/fmu/in/offboard_control_mode",
            self.cb_mode, qos_px4)

        # ── 커스텀 토픽 (엔진·UWB 노드 발행) ──
        self.create_subscription(Float32MultiArray, "/uwb_range",
                                 self.cb_uwb, 10)
        self.create_subscription(Float32MultiArray, "/uwb_range_true",
                                 self.cb_uwb_true, 10)
        self.create_subscription(Float32MultiArray, "/external_force_truth",
                                 self.cb_force, 10)
        self.create_subscription(Float32MultiArray, "/payload_event_truth",
                                 self.cb_payload, 10)
        self.create_subscription(Float32MultiArray, "/wind_truth",
                                 self.cb_wind, 10)
        self.create_subscription(Float32MultiArray, "/disturbance_truth",
                                 self.cb_dist, 10)
        self.create_subscription(Odometry, "/gt/odometry", self.cb_gt, 10)

        # ── datagen 제어 (자동 모드) ──
        self.create_subscription(String, "/datagen/scenario",
                                 self.cb_scenario, 10)
        self.create_subscription(String, "/datagen/control",
                                 self.cb_control, 10)

        self.mode_pub = None
        if self.publish_offboard_heartbeat:
            self.mode_pub = self.create_publisher(
                OffboardControlMode, f"{ns}/fmu/in/offboard_control_mode",
                qos_px4)

        self.status_timer = self.create_timer(1.0, self.print_status)
        if self.clock_mode != "gt":
            self.log_timer = self.create_timer(self.dt, self.log_step)
        else:
            self.log_timer = None       # cb_gt 이 샘플 클럭

        self.get_logger().info(
            "\n========================================================\n"
            " Unified Sim Logger (Isaac) Ready\n"
            "========================================================\n"
            f" Save path : {self.save_dir}\n"
            f" Mode      : {'AUTO (commander-driven)' if self.auto_mode else 'MANUAL (Enter to save)'}\n"
            f" Clock     : {self.clock_mode} (dt {GT_DT if self.clock_mode == 'gt' else self.dt:.3f} s)\n"
            f" PX4 ns    : '{ns}'\n"
            f" Heartbeat : {'ON' if self.publish_offboard_heartbeat else 'OFF'}\n"
            " Missing / invalid data are stored as zeros.\n"
            "========================================================")

    # ---------------- ns 자동 탐지 ----------------
    def _resolve_ns(self, configured: str) -> str:
        if configured != "auto":
            return configured
        try:
            time.sleep(1.0)
            for name, _ in self.get_topic_names_and_types():
                if name.endswith("/fmu/out/vehicle_odometry"):
                    return name.rsplit("/fmu", 1)[0]
        except Exception:
            pass
        return ""

    # ---------------- 캐시 ----------------
    def update_cache(self, key: str, values: Iterable[float]):
        vector = as_fixed_vector(values, DATA_DIMS[key])
        now = time.monotonic()
        with self.data_lock:
            if vector is None:
                self.latest[key] = np.zeros(DATA_DIMS[key], dtype=float)
                self.last_message_valid[key] = False
                return
            self.latest[key] = vector
            self.last_valid_time[key] = now
            self.last_message_valid[key] = True

    # ---------------- 콜백 (woong 판 유지) ----------------
    def cb_gps(self, msg):
        self.update_cache("gps", [msg.latitude_deg, msg.longitude_deg,
                                  msg.altitude_ellipsoid_m])

    def cb_mode(self, msg):
        self.update_cache("mode", [float(msg.position), float(msg.velocity),
                                   float(msg.acceleration), float(msg.attitude),
                                   float(msg.body_rate)])

    def cb_u(self, msg):
        self.update_cache("u", [msg.roll, msg.pitch, msg.yaw, msg.throttle])

    def cb_imu(self, msg):
        self.update_cache("imu", [
            float(msg.timestamp),
            msg.accelerometer_m_s2[0], msg.accelerometer_m_s2[1],
            msg.accelerometer_m_s2[2],
            msg.gyro_rad[0], msg.gyro_rad[1], msg.gyro_rad[2]])

    def cb_odom(self, msg):
        try:
            roll, pitch, yaw = quat_to_euler_rpy(
                msg.q[0], msg.q[1], msg.q[2], msg.q[3])
            values = [msg.position[0], msg.position[1], msg.position[2],
                      msg.velocity[0], msg.velocity[1], msg.velocity[2],
                      roll, pitch, yaw]
        except (IndexError, TypeError, AttributeError):
            values = [float("nan")] * DATA_DIMS["odom"]
        self.update_cache("odom", values)

    def cb_local(self, msg):
        self.update_cache("local", [
            msg.x, msg.y, msg.z, msg.vx, msg.vy, msg.vz,
            msg.ax, msg.ay, msg.az, msg.dist_bottom, msg.heading])

    def cb_uwb(self, msg):
        self.update_cache("uwb", msg.data)

    def cb_uwb_true(self, msg):
        self.update_cache("uwb_true", msg.data)

    def cb_force(self, msg):
        self.update_cache("force", msg.data)

    def cb_payload(self, msg):
        self.update_cache("payload", msg.data)

    def cb_wind(self, msg):
        self.update_cache("wind", msg.data)

    def cb_dist(self, msg):
        self.update_cache("dist", msg.data)

    def cb_gt(self, msg):
        """엔진 참값 (ENU). clock_mode='gt' 면 이 콜백이 샘플 클럭이다
        (1 메시지 = 0.02 sim-s, RTF 불변 — manual_session.py 와 같은 트릭)."""
        q = msg.pose.pose.orientation           # [x,y,z,w]
        roll, pitch, yaw = quat_to_euler_rpy(q.w, q.x, q.y, q.z)
        self.update_cache("gt", [
            msg.pose.pose.position.x, msg.pose.pose.position.y,
            msg.pose.pose.position.z,
            msg.twist.twist.linear.x, msg.twist.twist.linear.y,
            msg.twist.twist.linear.z,
            roll, pitch, yaw])
        self.gt_count += 1
        if self.clock_mode == "gt":
            self.log_step(sim_t=self.gt_count * GT_DT)

    # ---------------- datagen 제어 (자동 모드) ----------------
    def cb_scenario(self, msg):
        try:
            d = json.loads(msg.data)
            self.scenario_json = msg.data
            self.traj_id = int(d.get("traj_id", self.traj_id))
            self.split = str(d.get("split", self.split))
        except Exception:
            pass

    def cb_control(self, msg):
        cmd = msg.data.strip()
        if not self.auto_mode:
            if cmd == "shutdown":
                self.stop_requested = True
            return
        if cmd == "start_log":
            with self.data_lock:
                self.saved = {k: [] for k in DATA_DIMS}
                self.saved_t = []
                self.sample_cnt = 0
                self.gt_count = 0
            self.recording = True
            self.get_logger().info(
                f"▶ 기록 시작: {self.split} #{self.traj_id:04d}")
        elif cmd == "stop_save":
            self.recording = False
            self.save_mat(auto_name=True)
        elif cmd == "reset":
            self.recording = False
        elif cmd == "shutdown":
            self.recording = False
            self.stop_requested = True

    # ---------------- heartbeat (기본 OFF) ----------------
    def publish_offboard_mode_if_enabled(self):
        if self.mode_pub is None:
            return
        m = OffboardControlMode()
        m.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        m.position = False
        m.velocity = True
        m.acceleration = False
        m.attitude = False
        m.body_rate = False
        self.mode_pub.publish(m)
        self.update_cache("mode", [0.0, 1.0, 0.0, 0.0, 0.0])

    # ---------------- 샘플링 ----------------
    def log_step(self, sim_t=None):
        if self.stop_requested or not self.recording:
            return
        self.publish_offboard_mode_if_enabled()
        t = sim_t if sim_t is not None \
            else time.monotonic() - self.t0_monotonic
        with self.data_lock:
            snapshot = {k: v.copy() for k, v in self.latest.items()}
        self.saved_t.append([float(t)])
        for k in DATA_DIMS:
            self.saved[k].append(snapshot[k].tolist())
        self.sample_cnt += 1

    # ---------------- 상태 표시 (woong 판 유지) ----------------
    def topic_is_alive(self, key, now):
        with self.data_lock:
            lt = self.last_valid_time[key]
            lv = self.last_message_valid[key]
        return lv and lt is not None and (now - lt) <= self.stale_timeout_sec

    def print_status(self):
        now = time.monotonic()
        keys = tuple(DATA_DIMS.keys())
        cur = tuple(self.topic_is_alive(k, now) for k in keys)

        def fmt():
            return " ".join(f"{TOPIC_LABELS[k]}[{'O' if a else 'X'}]"
                            for k, a in zip(keys, cur))

        rec = "REC" if self.recording else "idle"
        if self.last_reported_status is None:
            self.last_reported_status = cur
            self.get_logger().info(
                f"Initial status | {rec} | Samples: {self.sample_cnt} | {fmt()}")
            return
        if cur == self.last_reported_status:
            self.pending_status = None
            self.pending_status_count = 0
            return
        if cur != self.pending_status:
            self.pending_status = cur
            self.pending_status_count = 1
            return
        self.pending_status_count += 1
        if self.pending_status_count < self.status_confirm_checks:
            return
        changed = [TOPIC_LABELS[k] for k, o, n in
                   zip(keys, self.last_reported_status, cur) if o != n]
        self.last_reported_status = cur
        self.pending_status = None
        self.pending_status_count = 0
        self.get_logger().info(
            f"Changed: {', '.join(changed)} | {rec} | "
            f"Samples: {self.sample_cnt} | {fmt()}")

    # ---------------- MAT 저장 ----------------
    def build_output_path(self, auto_name: bool) -> str:
        stamp = datetime.datetime.now().strftime("%y%m%d_%H%M%S")
        if auto_name:
            name = f"{self.split}_{self.traj_id:04d}_{stamp}_sim_data.mat"
        else:
            name = f"{stamp}_sim_data.mat"
        return os.path.join(self.save_dir, name)

    def save_mat(self, auto_name: bool = False):
        with self.save_lock:
            if self.sample_cnt == 0:
                self.get_logger().warning("샘플 0개 — 저장 생략")
                return
            path = self.build_output_path(auto_name)
            eff_dt = GT_DT if self.clock_mode == "gt" else self.dt
            mat = {"saved_t": to_matrix(self.saved_t, 1),
                   "dt": np.array([[eff_dt]], dtype=float),
                   "anchors": np.asarray(Config().anchors, dtype=float),
                   "scenario_json": self.scenario_json}
            key_map = {"force": "saved_force_truth"}
            for k in DATA_DIMS:
                mat[key_map.get(k, f"saved_{k}")] = \
                    to_matrix(self.saved[k], DATA_DIMS[k])
            try:
                savemat(path, mat, do_compression=True)
            except Exception as e:
                self.get_logger().error(f"MAT 저장 실패: {e}")
                return
            self.files_saved += 1
            self.get_logger().info(
                "\n========================================================\n"
                f"Data saved: {path}\n"
                f"Samples   : {self.sample_cnt} "
                f"({self.sample_cnt * eff_dt:.1f} s)\n"
                "========================================================")
            # 다음 궤적 대비 버퍼 초기화 (자동 모드)
            with self.data_lock:
                self.saved = {k: [] for k in DATA_DIMS}
                self.saved_t = []
                self.sample_cnt = 0


def wait_for_enter(node: SimLoggerUnified):
    try:
        if node.auto_mode:
            input("\n[ENTER]를 누르면 로거를 종료합니다 "
                  "(저장은 stop_save 가 궤적별로 수행).\n")
            node.stop_requested = True
        else:
            input("\n[ENTER]를 누르면 데이터를 저장하고 종료합니다.\n")
            node.recording = False
            node.save_mat(auto_name=False)
            node.stop_requested = True
    except (EOFError, KeyboardInterrupt):
        node.stop_requested = True


def main(args=None):
    rclpy.init(args=args)
    node = SimLoggerUnified()
    th = threading.Thread(target=wait_for_enter, args=(node,), daemon=True)
    th.start()
    try:
        while rclpy.ok() and not node.stop_requested:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.stop_requested = True
    finally:
        try:
            node.status_timer.cancel()
            if node.log_timer is not None:
                node.log_timer.cancel()
        except Exception:
            pass
        # 수동 모드에서 Ctrl-C 로 나올 때 미저장분 저장
        if not node.auto_mode and node.sample_cnt > 0:
            node.save_mat(auto_name=False)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        th.join(timeout=0.5)


if __name__ == "__main__":
    main()
