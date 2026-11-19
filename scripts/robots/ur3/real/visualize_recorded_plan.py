#!/usr/bin/env python3
"""Exibe uma aproximacao de um plano, sem comandar o robo."""

import argparse
import numpy as np
import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray

from plan_hand_readonly import UR3AutonomousController, plan


# Valores arredondados registrados no teste; nao representam a pose atual.
RECORDED_HAND = np.array([-0.1869, -0.5603, 0.3654])
RECORDED_JOINTS = [-0.0078, -1.5665, 0.0095, -1.5637, -0.0059, -0.0031]
TOPIC = "/ur3_plan_readonly/markers"


def parse_plan_arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--hand", type=float, nargs=3, metavar=("X", "Y", "Z"),
                        help="alvo em metros no frame base")
    parser.add_argument("--joints", type=float, nargs=6, metavar=("Q1", "Q2", "Q3", "Q4", "Q5", "Q6"),
                        help="juntas iniciais em radianos")
    args = parser.parse_args()
    if (args.hand is None) != (args.joints is None):
        parser.error("--hand e --joints devem ser fornecidos juntos")
    if args.hand is not None:
        if not np.all(np.isfinite(args.hand)) or not np.all(np.isfinite(args.joints)):
            parser.error("alvo e juntas devem conter valores finitos")
        return np.array(args.hand), args.joints
    return RECORDED_HAND, RECORDED_JOINTS


def point(position):
    return Point(x=float(position[0]), y=float(position[1]), z=float(position[2]))


def marker(marker_id, marker_type, width, color):
    msg = Marker()
    msg.header.frame_id = "base"
    msg.ns = "plano_aproximado"
    msg.id = marker_id
    msg.type = marker_type
    msg.action = Marker.ADD
    msg.pose.orientation.w = 1.0
    msg.scale.x = width
    msg.scale.y = width
    msg.scale.z = width
    msg.color.r, msg.color.g, msg.color.b, msg.color.a = color
    return msg


def make_markers(controller, trajectory, target, sample_count=11):
    if not trajectory or sample_count < 2:
        raise ValueError("A trajetoria deve conter pontos e ao menos duas amostras.")
    tcp_line = marker(0, Marker.LINE_STRIP, 0.01, (0.0, 0.9, 1.0, 1.0))
    arm_lines = marker(1, Marker.LINE_LIST, 0.006, (1.0, 0.6, 0.0, 0.65))
    end = marker(2, Marker.SPHERE, 0.04, (1.0, 0.1, 0.1, 1.0))
    end.pose.position = point(target)

    indexes = set(np.linspace(0, len(trajectory) - 1, sample_count, dtype=int))
    for index, step in enumerate(trajectory):
        transforms = controller.forward_kinematics(step["positions"])
        tcp = transforms[-1] @ controller.TOOL_OFFSET
        tcp_line.points.append(point(tcp[:3, 3]))
        if index in indexes:
            positions = [t[:3, 3] for t in transforms] + [tcp[:3, 3]]
            for start, finish in zip(positions, positions[1:]):
                arm_lines.points.extend((point(start), point(finish)))
    return MarkerArray(markers=[tcp_line, arm_lines, end])


class RecordedPlanViewer(Node):
    def __init__(self, markers):
        super().__init__("ur3_recorded_plan_viewer")
        qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.publisher = self.create_publisher(MarkerArray, TOPIC, qos)
        self.markers = markers
        self.timer = self.create_timer(1.0, self.publish)
        self.publish()

    def publish(self):
        stamp = self.get_clock().now().to_msg()
        for item in self.markers.markers:
            item.header.stamp = stamp
        self.publisher.publish(self.markers)


def main():
    hand, joints = parse_plan_arguments()
    controller = UR3AutonomousController()
    _, _, trajectory, error = plan(controller, hand, joints)
    markers = make_markers(controller, trajectory, hand)
    rclpy.init()
    node = RecordedPlanViewer(markers)
    try:
        print(f"Marcadores publicados em {TOPIC}. Ctrl+C para encerrar.", flush=True)
        print(f"Alvo em base: {hand.tolist()}; juntas iniciais: {joints}", flush=True)
        print("Ponto e juntas fornecidos ou registrados nao sao necessariamente dados atuais.", flush=True)
        print(f"FK do alvo: erro {error:.6f} m. Nenhum comando de movimento enviado.", flush=True)
        print("Linhas de juntas sao aproximacoes DH: nao mostram volumes nem colisoes.", flush=True)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
