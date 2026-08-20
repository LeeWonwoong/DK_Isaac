#!/usr/bin/env python3
"""
nodes/force_injector.py — 키보드 수평 충격 주입기 (woong force_injector_plus 이식)

woong(가제보) 판과의 차이:
  * `gz topic … EntityWrench` subprocess → `/datagen/impact` ROS 토픽.
    실제 힘 인가는 Isaac 엔진(run_datagen.py)이 물리 스텝에서 수행한다.
  * truth(/external_force_truth)는 이 노드가 아니라 **엔진이** 발행한다
    — 시나리오 자동 충격과 수동 충격이 같은 truth 로 찍힌다.
  * 세기 단위가 힘(N)이 아니라 **임펄스(N·s)**: 가제보 EntityWrench 는
    메시지당 1 물리스텝만 힘이 걸리지만 Isaac 은 duration 동안 연속
    인가하므로, 재현 가능한 물리량은 임펄스다. Δv ≈ J / 1.5 kg.
  * 다방향: 'd' 로 방향 모드 순환 (RANDOM → CYCLE8 → FIXED +Y).

키
--
1~5 : 해당 세기의 수평 충격 (J = 1/2/3/4.5/6 N·s, 0.15 s)
d   : 방향 모드 전환 (랜덤 / 45° 씩 순환 / +Y 고정)
r   : 진행 중·대기 중 충격 취소
q   : 종료

주 사용처는 파이프라인 **테스트**다 — 데이터 자동 수집은
datagen/launch_collect.sh 가 시나리오(impact 타입)로 같은 이벤트를 만든다.
"""
import json
import math
import os
import random
import select
import sys
import termios
import threading
import tty
from dataclasses import dataclass
from typing import Dict

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


@dataclass(frozen=True)
class ImpactSpec:
    impulse_ns: float
    label: str


IMPACT_SPECS: Dict[int, ImpactSpec] = {
    1: ImpactSpec(1.0, "Level 1"),
    2: ImpactSpec(2.0, "Level 2"),
    3: ImpactSpec(3.0, "Level 3"),
    4: ImpactSpec(4.5, "Level 4"),
    5: ImpactSpec(6.0, "Level 5"),
}
DURATION_S = 0.15
DIR_MODES = ("random", "cycle8", "fixed+y")


class ForceInjector(Node):
    def __init__(self):
        super().__init__("force_injector")
        self.pub = self.create_publisher(String, "/datagen/impact", 10)
        self.dir_mode = 0          # index into DIR_MODES
        self.cycle_idx = 0         # for cycle8
        self.event_count = 0
        self.get_logger().info(self.ready_message())

    def ready_message(self):
        levels = " | ".join(f"{k}: {s.impulse_ns:.1f} N·s"
                            for k, s in IMPACT_SPECS.items())
        return (
            "\n========================================================\n"
            " Force Injector (Isaac) Ready — 수평 충격, 임펄스 기준\n"
            "========================================================\n"
            f" Levels   : {levels}  (duration {DURATION_S:.2f} s)\n"
            f" Dir mode : {DIR_MODES[self.dir_mode]}\n"
            "--------------------------------------------------------\n"
            " 1~5 : 충격 주입   d : 방향 모드   r : 취소   q : 종료\n"
            "========================================================")

    def next_dir_rad(self) -> float:
        mode = DIR_MODES[self.dir_mode]
        if mode == "random":
            return random.uniform(0.0, 2.0 * math.pi)
        if mode == "cycle8":
            th = self.cycle_idx * math.pi / 4.0
            self.cycle_idx = (self.cycle_idx + 1) % 8
            return th
        return math.pi / 2.0        # fixed +Y (woong 원판과 동일 방향)

    def inject(self, level: int):
        spec = IMPACT_SPECS[level]
        th = self.next_dir_rad()
        self.event_count += 1
        msg = String()
        msg.data = json.dumps({"impulse_ns": spec.impulse_ns,
                               "dir_rad": th,
                               "duration_s": DURATION_S})
        self.pub.publish(msg)
        self.get_logger().info(
            f"Impact #{self.event_count}: {spec.label}, "
            f"J={spec.impulse_ns:.1f} N·s @ {math.degrees(th):.0f}° "
            f"({DIR_MODES[self.dir_mode]})")

    def cancel(self):
        msg = String()
        msg.data = json.dumps({"cancel": True})
        self.pub.publish(msg)
        self.get_logger().warning("충격 취소 전송")

    def toggle_dir_mode(self):
        self.dir_mode = (self.dir_mode + 1) % len(DIR_MODES)
        self.get_logger().info(f"방향 모드 → {DIR_MODES[self.dir_mode]}")


def keyboard_loop(node: ForceInjector, stop: threading.Event):
    if not sys.stdin.isatty():
        node.get_logger().error("표준입력이 터미널이 아닙니다.")
        return
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    try:
        tty.setcbreak(fd)
        while rclpy.ok() and not stop.is_set():
            r, _, _ = select.select([sys.stdin], [], [], 0.1)
            if not r:
                continue
            key = os.read(fd, 1).lower()
            if key in (b"1", b"2", b"3", b"4", b"5"):
                node.inject(int(key.decode()))
            elif key == b"d":
                node.toggle_dir_mode()
            elif key == b"r":
                node.cancel()
            elif key == b"q":
                node.get_logger().info("종료합니다.")
                stop.set()
                if rclpy.ok():
                    rclpy.shutdown()
                break
    except KeyboardInterrupt:
        stop.set()
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)


def main(args=None):
    rclpy.init(args=args)
    node = ForceInjector()
    stop = threading.Event()
    th = threading.Thread(target=keyboard_loop, args=(node, stop), daemon=True)
    th.start()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        stop.set()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        th.join(timeout=1.0)


if __name__ == "__main__":
    main()
