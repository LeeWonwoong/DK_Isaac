#!/usr/bin/env python3
"""
nodes/virtual_uwb_publisher.py — 가상 UWB (woong virtual_uwb_publisher 이식)

woong(가제보) 판과의 차이:
  * 기준 위치: PX4 EKF(/fmu/out/vehicle_odometry) 대신 엔진 참값
    (/gt/odometry, ENU)을 쓴다 — 물리적으로 올바른 가상 UWB.
    NED→ENU 변환·초기위치 캘리브레이션이 불필요해졌다.
  * 앵커 좌표는 config.anchors 가 단일 출처 (woong 10×10 m 배치로 통일).
  * 노이즈 모델은 동일: 앵커별 σ ~ U(0.04, 0.06) m 고정 후 가우시안.

토픽:
  /uwb_range        Float32MultiArray[4]  노이즈 낀 거리 (학습 입력)
  /uwb_range_true   Float32MultiArray[4]  참 거리 (평가용)

실행 (일반 파이썬 환경, colcon 불필요):
  python3 nodes/virtual_uwb_publisher.py
환경변수:
  UWB_SEED       노이즈 시드 (기본 0 = 비결정)
  UWB_RATE_DIV   발행 데시메이션 (기본 1 = gt 50 Hz 그대로; 5 → 10 Hz)
"""
import os
import sys

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray
from nav_msgs.msg import Odometry

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from config import Config                                  # noqa: E402


class VirtualUwbPublisher(Node):
    def __init__(self):
        super().__init__("virtual_uwb_publisher")

        self.anchors = np.asarray(Config().anchors, dtype=float)   # [4,3] ENU

        seed = int(os.environ.get("UWB_SEED", "0"))
        rng = np.random.default_rng(seed if seed else None)
        self.rng = rng
        # woong 모델: 앵커별 σ 를 세션 시작 시 한 번 뽑아 고정 (평균 ~5 cm)
        self.noise_stds = rng.uniform(0.04, 0.06, size=len(self.anchors))

        self.rate_div = max(1, int(os.environ.get("UWB_RATE_DIV", "1")))
        self._n = 0

        self.pub_noisy = self.create_publisher(Float32MultiArray, "/uwb_range", 10)
        self.pub_true = self.create_publisher(Float32MultiArray, "/uwb_range_true", 10)
        self.create_subscription(Odometry, "/gt/odometry", self.cb_gt, 10)

        self.get_logger().info(
            f"virtual UWB ready — anchors:\n{self.anchors}\n"
            f"sigma={np.round(self.noise_stds, 3)} m, "
            f"rate=50/{self.rate_div} Hz (GT-based)")

    def cb_gt(self, msg):
        self._n += 1
        if self._n % self.rate_div:
            return
        p = np.array([msg.pose.pose.position.x,
                      msg.pose.pose.position.y,
                      msg.pose.pose.position.z])
        true_r = np.linalg.norm(self.anchors - p, axis=1)
        noisy_r = true_r + self.rng.normal(0.0, self.noise_stds)

        mt = Float32MultiArray(); mt.data = [float(x) for x in true_r]
        self.pub_true.publish(mt)
        mn = Float32MultiArray(); mn.data = [float(x) for x in noisy_r]
        self.pub_noisy.publish(mn)


def main(args=None):
    rclpy.init(args=args)
    node = VirtualUwbPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
