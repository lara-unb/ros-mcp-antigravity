#!/usr/bin/env python3
"""Valida a calibracao manual camera->robo comparando a mao rastreada com o TCP do UR3.

Uso: coloque a mao exatamente na ponta da garra (TCP) e mantenha-a parada
durante a amostragem. O script espera `--countdown` segundos (para voce se
posicionar), amostra por `--duration` segundos e imprime/grava a diferenca
entre a posicao da mao (k1_*_hand_<id>) e a do TCP, ambas em base_link.

Requer ROS 2 Humble carregado no host, com o driver do UR3 e o nite2_tracker
rodando e a tf estatica base_link->k1 publicada.
"""

import argparse
import re
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

HAND_RE = re.compile(r"Frame (k1_(?:left|right)_hand_(\d+)) exists")


def quat_to_rot(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--countdown", type=float, default=60.0, help="segundos antes de amostrar")
    parser.add_argument("--duration", type=float, default=15.0, help="segundos de amostragem")
    parser.add_argument("--tcp-offset", type=float, default=0.1872,
                        help="distancia (m) de tool0 ate o TCP ao longo de z (RG2: 0.1872)")
    parser.add_argument("--robot-frame", default="base_link")
    parser.add_argument("--out", default="/tmp/calib_validation.txt")
    args = parser.parse_args()

    rclpy.init()
    node = Node("calib_validation")
    buf = Buffer()
    TransformListener(buf, node)

    def spin_for(seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.05)

    lines = []

    def log(msg):
        print(msg, flush=True)
        lines.append(msg)

    log(f"Posicione a mao na ponta da garra. Amostragem comeca em {args.countdown:.0f}s.")
    t0 = time.time()
    while time.time() - t0 < args.countdown:
        left = args.countdown - (time.time() - t0)
        if int(left) % 10 == 0:
            print(f"  ... {left:.0f}s", flush=True)
        spin_for(1.0)

    log("Amostrando...")
    samples = {}
    frames_used = {}
    end = time.time() + args.duration
    while time.time() < end:
        spin_for(0.2)
        try:
            tool = buf.lookup_transform(args.robot_frame, "tool0", Time())
        except Exception:
            continue
        rot = quat_to_rot(tool.transform.rotation)
        t = tool.transform.translation
        tcp = np.array([t.x, t.y, t.z]) + rot @ np.array([0.0, 0.0, args.tcp_offset])

        best_per_user = {}
        for name, user in HAND_RE.findall(buf.all_frames_as_string()):
            try:
                tr = buf.lookup_transform(args.robot_frame, name, Time())
            except Exception:
                continue
            age = node.get_clock().now().nanoseconds * 1e-9 - (
                tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9)
            if age > 1.0:
                continue
            hand = np.array([tr.transform.translation.x, tr.transform.translation.y,
                             tr.transform.translation.z])
            dist = np.linalg.norm(hand - tcp)
            if user not in best_per_user or dist < best_per_user[user][0]:
                best_per_user[user] = (dist, name, hand)
        for user, (_, name, hand) in best_per_user.items():
            samples.setdefault(user, []).append((hand, tcp))
            frames_used.setdefault(user, {})
            frames_used[user][name] = frames_used[user].get(name, 0) + 1

    if not samples:
        log("SEM AMOSTRAS: nenhuma mao rastreada recente (k1_*_hand_*) ou tf do UR3 ausente.")
    for user, user_samples in sorted(samples.items()):
        hands = np.array([x[0] for x in user_samples])
        tcps = np.array([x[1] for x in user_samples])
        mean_diff = (hands - tcps).mean(axis=0)
        log(f"=== Usuario {user}: {len(user_samples)} amostras, frames {frames_used[user]}")
        log(f"TCP  (base_link, m): {np.round(tcps.mean(axis=0), 3)}")
        log(f"Mao  (base_link, m): {np.round(hands.mean(axis=0), 3)}")
        log(f"Diferenca mao-TCP [dx dy dz] (m): {np.round(mean_diff, 3)}")
        log(f"Norma do erro medio: {np.linalg.norm(mean_diff):.3f} m")
        log(f"Desvio padrao da mao [x y z] (m): {np.round(hands.std(axis=0), 3)}")

    with open(args.out, "w") as f:
        f.write("\n".join(lines) + "\n")
    print(f"Resultado gravado em {args.out}")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
