#!/usr/bin/env python3
"""
nodes/payload_injector.py — 키보드 페이로드 주입기 (woong payload_injector_plus 이식)

woong(가제보) 판과의 차이:
  * 가제보 Breadcrumbs(실물 블록 스폰) → `/datagen/payload` ROS 토픽.
    Isaac 엔진이 body 의 질량·관성을 실제로 바꾸고(누적), 부착 순간의
    하강 운동량 임펄스를 인가한다. PX4 는 계속 nominal 질량을 믿는다.
  * truth 5종(/payload_event_truth 12차원, /payload_total_mass,
    /payload_box_count, /payload_deployed)은 **엔진이** 발행한다 —
    시나리오 자동 페이로드와 수동 페이로드가 같은 truth 로 찍힌다.

키
--
1~5 : 0.10 / 0.20 / 0.35 / 0.50 / 0.70 kg 블록 누적 추가 (woong 과 동일)
r   : 전체 제거 (nominal 질량 복귀)
q   : 종료

주 사용처는 파이프라인 **테스트**다 — 데이터 자동 수집은
datagen/launch_collect.sh 가 시나리오(payload_multi 타입)로 만든다.
"""
import json
import os
import select
import sys
import termios
import threading
import tty
from typing import Dict

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

PAYLOAD_MASSES: Dict[int, float] = {1: 0.10, 2: 0.20, 3: 0.35, 4: 0.50, 5: 0.70}


class PayloadInjector(Node):
    def __init__(self):
        super().__init__("payload_injector")
        self.pub = self.create_publisher(String, "/datagen/payload", 10)
        self.local_count = 0
        self.local_mass = 0.0
        self.get_logger().info(self.ready_message())

    def ready_message(self):
        masses = " | ".join(f"{k}: {m:.2f} kg" for k, m in PAYLOAD_MASSES.items())
        return (
            "\n========================================================\n"
            " Payload Injector (Isaac) Ready — 누적 질량 주입\n"
            "========================================================\n"
            f" Payloads : {masses}\n"
            "--------------------------------------------------------\n"
            " 1~5 : 블록 추가   r : 전체 제거   q : 종료\n"
            "========================================================")

    def add(self, ptype: int):
        m = PAYLOAD_MASSES[ptype]
        self.local_count += 1
        self.local_mass += m
        msg = String()
        msg.data = json.dumps({"action": "add", "mass": m, "type": ptype})
        self.pub.publish(msg)
        self.get_logger().info(
            f"추가: type {ptype} ({m:.2f} kg) | "
            f"이 노드 누적 {self.local_count}개, {self.local_mass:.2f} kg")

    def clear(self):
        msg = String()
        msg.data = json.dumps({"action": "clear"})
        self.pub.publish(msg)
        self.get_logger().warning(
            f"전체 제거 요청 (이 노드 누적 {self.local_count}개)")
        self.local_count = 0
        self.local_mass = 0.0


def keyboard_loop(node: PayloadInjector, stop: threading.Event):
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
                node.add(int(key.decode()))
            elif key == b"r":
                node.clear()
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
    node = PayloadInjector()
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
