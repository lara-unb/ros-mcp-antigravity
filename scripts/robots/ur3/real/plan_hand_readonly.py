#!/usr/bin/env python3
"""Calcula uma trajetoria hipotetica para uma mao; nunca envia movimento."""

import argparse
import math
import os
import re
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformException, TransformListener
import yaml

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "../shared")))
from ur3_controller import UR3AutonomousController


HAND_PATTERN = re.compile(r"^k1_right_hand_([0-9]+)$")
MAX_AGE = 1.0


def candidate_hands(frames):
    """IDs conhecidos em ordem numerica, incluindo IDs superiores a cinco."""
    candidates = []
    for frame in frames:
        match = HAND_PATTERN.fullmatch(frame)
        if match:
            candidates.append((int(match.group(1)), frame))
    return sorted(candidates)


def fresh(stamp, now_ns):
    age = (now_ns - (stamp.sec * 1_000_000_000 + stamp.nanosec)) / 1e9
    return 0.0 <= age <= MAX_AGE


def joint_positions(msg, names):
    if len(msg.name) != len(msg.position) or len(set(msg.name)) != len(msg.name):
        raise ValueError("Mensagem de juntas invalida ou com nomes duplicados.")
    by_name = dict(zip(msg.name, msg.position))
    if any(name not in by_name for name in names):
        raise ValueError("Mensagem nao contem todas as juntas do UR3.")
    values = [by_name[name] for name in names]
    if not all(math.isfinite(value) for value in values):
        raise ValueError("Telemetria de juntas contem valores nao finitos.")
    return values


class ReadOnlySnapshot(Node):
    def __init__(self):
        super().__init__("ur3_hand_plan_readonly")
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.joints = None
        self.create_subscription(JointState, "/joint_states", self.on_joints, qos_profile_sensor_data)

    def on_joints(self, msg):
        self.joints = msg

    def snapshot(self, names):
        now_ns = self.get_clock().now().nanoseconds
        if self.joints is None or not fresh(self.joints.header.stamp, now_ns):
            raise RuntimeError("Sem telemetria recente de juntas.")
        q = joint_positions(self.joints, names)
        frames = yaml.safe_load(self.buffer.all_frames_as_yaml()) or {}
        for user_id, frame in candidate_hands(frames):
            try:
                hand = self.buffer.lookup_transform("base", frame, Time())
            except TransformException:
                continue
            if not fresh(hand.header.stamp, now_ns):
                continue
            xyz = hand.transform.translation
            position = np.array([xyz.x, xyz.y, xyz.z])
            if not np.all(np.isfinite(position)):
                raise RuntimeError(f"Posicao invalida para {frame}.")
            return user_id, frame, position, q
        raise RuntimeError("Nenhuma mao direita recente entre os usuarios conhecidos.")


def plan(controller, hand, q):
    tcp = controller.forward_kinematics_tcp(q)
    target, ok = controller.inverse_kinematics_tcp(hand, tcp[:3, :3], q)
    if not ok:
        raise RuntimeError("IK nao encontrou solucao para o alvo com a orientacao atual do TCP.")
    reached = controller.forward_kinematics_tcp(target)
    position_error = np.linalg.norm(reached[:3, 3] - hand)
    rotation_error = np.linalg.norm(reached[:3, :3] - tcp[:3, :3], ord="fro")
    if not np.isfinite(position_error) or not np.isfinite(rotation_error):
        raise RuntimeError("A solucao cinematica contem valores nao finitos.")
    if position_error > 0.005 or rotation_error > 0.02:
        raise RuntimeError(
            f"Solucao IK inconsistente: erro de posicao {position_error:.4f} m, "
            f"erro de rotacao {rotation_error:.4f}."
        )
    trajectory = controller.generate_cycloidal_trajectory(q, target)
    return tcp, target, trajectory, position_error


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--countdown", type=float, default=5.0, help="tempo para se posicionar (s)")
    parser.add_argument("--timeout", type=float, default=10.0, help="tempo maximo para obter dados (s)")
    args = parser.parse_args()
    if not math.isfinite(args.countdown) or args.countdown < 0:
        parser.error("--countdown deve ser um numero finito nao negativo")
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("--timeout deve ser um numero finito positivo")

    rclpy.init()
    node = ReadOnlySnapshot()
    controller = UR3AutonomousController()
    try:
        print("SOMENTE CALCULO: nenhum comando de movimento sera enviado.", flush=True)
        print(f"Posicione-se diante do Kinect. Coleta em {args.countdown:g} s.", flush=True)
        start = time.monotonic()
        deadline = start + args.countdown + args.timeout
        last_error = "Nenhuma amostra recebida."
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if time.monotonic() < start + args.countdown:
                continue
            try:
                user_id, frame, hand, q = node.snapshot(controller.joint_names)
                break
            except (RuntimeError, ValueError) as exc:
                last_error = str(exc)
        else:
            raise RuntimeError(f"Tempo esgotado: {last_error}")

        print(f"Usuario selecionado: {user_id} ({frame})")
        print(f"Mao em base (m): {np.round(hand, 4).tolist()}")
        print(f"Juntas atuais (rad): {np.round(q, 4).tolist()}")
        initial_tcp = controller.forward_kinematics_tcp(q)[:3, 3]
        print(f"TCP inicial em base (m): {np.round(initial_tcp, 4).tolist()}")
        print(f"Distancia TCP-mao: {np.linalg.norm(hand - initial_tcp):.3f} m")
        _, target, trajectory, error = plan(controller, hand, q)
        duration = trajectory[-1]["time_from_start"]
        seconds = duration["sec"] + duration["nanosec"] * 1e-9
        print(f"Juntas calculadas (rad): {np.round(target, 4).tolist()}")
        print(f"Trajetoria hipotetica: {len(trajectory)} pontos, {seconds:.2f} s")
        print(f"Erro FK no alvo: {error:.6f} m")
        print("Nao verifica colisoes, seguranca, calibracao nem viabilidade de execucao.")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    try:
        main()
    except (RuntimeError, ValueError) as exc:
        sys.stdout.flush()
        print(f"ERRO: {exc}", file=sys.stderr)
        sys.exit(1)
