#!/usr/bin/env python3
"""Valida a calibracao camera->robo andando entre marcas no chao.

Como o Kinect so rastreia o corpo a ~1,5-4 m (longe do alcance do UR3), a
validacao compara DESLOCAMENTOS conhecidos, medidos com TRENA (nao a olho):

  P0 -> P1: s metros em linha reta, em direcao a lente do Kinect
  P0 -> P2: s metros para o lado, perpendicular a P0->P1, no lado do robo
            (o lado em que a base do UR3 esta em relacao ao Kinect)

Com os valores de static_camera_to_robot_tf.launch.py, o Kinect olha para +y
de base_link e o robo fica no lado -x do Kinect, entao o esperado e
P1-P0 = (0, -s, 0) e P2-P0 = (-s, 0, 0).

Em cada marca, fique parado de frente para o Kinect. O script reporta todos os
usuarios rastreados (objetos parados podem aparecer como usuarios). Espera
`--countdown` segundos (para voce andar ate la), amostra `--duration`
segundos e usa a mediana da posicao da junta (padrao: torso) em base_link.
"""

import argparse
import re
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--step", type=float, default=1.0, help="distancia entre marcas (m)")
    parser.add_argument("--countdown", type=float, default=30.0, help="segundos para chegar a cada marca")
    parser.add_argument("--duration", type=float, default=8.0, help="segundos de amostragem por marca")
    parser.add_argument("--joint", default="torso", help="junta usada (torso, head, right_hand, ...)")
    parser.add_argument("--robot-frame", default="base_link")
    parser.add_argument("--out", default="/tmp/calib_walk.txt")
    args = parser.parse_args()

    rclpy.init()
    node = Node("calib_walk")
    buf = Buffer()
    TransformListener(buf, node)
    frame_re = re.compile(rf"Frame (k1_{args.joint}_(\d+)) exists")
    lines = []

    def log(msg):
        print(msg, flush=True)
        lines.append(msg)

    def spin_for(seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.05)

    def measure(label, instruction):
        log(f"\n>>> {label}: {instruction}")
        t0 = time.time()
        while time.time() - t0 < args.countdown:
            left = args.countdown - (time.time() - t0)
            if int(left) % 10 == 0:
                print(f"  ... {left:.0f}s para amostrar", flush=True)
            spin_for(1.0)
        log("  amostrando (fique parado de frente para o Kinect)...")
        per_user = {}
        end = time.time() + args.duration
        while time.time() < end:
            spin_for(0.2)
            now = node.get_clock().now().nanoseconds * 1e-9
            for name, user in frame_re.findall(buf.all_frames_as_string()):
                try:
                    tr = buf.lookup_transform(args.robot_frame, name, Time())
                except Exception:
                    continue
                if now - (tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9) > 1.0:
                    continue
                t = tr.transform.translation
                per_user.setdefault(user, []).append([t.x, t.y, t.z])
        if not per_user:
            log("  SEM AMOSTRAS: nenhum usuario rastreado nesta marca.")
            return {}
        result = {}
        for user, pts in sorted(per_user.items()):
            pts = np.array(pts)
            result[user] = np.median(pts, axis=0)
            log(f"  usuario {user}: {len(pts)} amostras, posicao {np.round(result[user], 3)} m "
                f"(desvio {np.round(pts.std(axis=0), 3)})")
        return result

    s = args.step
    p0 = measure("P0", "va para a marca de referencia P0 (a ~3 m do Kinect) e pare ANTES da contagem acabar.")
    p1 = measure("P1", f"va {s:g} m (trena) em linha reta de P0 em direcao a lente do Kinect.")
    p2 = measure("P2", f"volte a P0 e va {s:g} m (trena) para o lado, perpendicular, no lado em que esta a base do UR3.")

    log("\n=== Resultado (em base_link) ===")
    common = sorted(set(p0) & set(p1) & set(p2))
    if not common:
        log("Nenhum usuario rastreado nas tres marcas; repita o teste.")
    for user in common:
        d1, d2 = p1[user] - p0[user], p2[user] - p0[user]
        log(f"Usuario {user}:")
        log(f"  P1-P0 = {np.round(d1, 3)}  esperado ~ [0 {-s:g} 0]")
        log(f"  P2-P0 = {np.round(d2, 3)}  esperado ~ [{-s:g} 0 0]")
        log(f"  Altura (z) em P0, P1, P2: {p0[user][2]:.3f} {p1[user][2]:.3f} {p2[user][2]:.3f} m")
    log("Ignore usuarios parados (desvio ~0 e deslocamento ~0): sao objetos. "
        "Sinal oposto em um eixo = espelhado/rotacao errada; valor em outro eixo = yaw errado; "
        "escala diferente = distancia errada.")

    with open(args.out, "w") as f:
        f.write("\n".join(lines) + "\n")
    print(f"Resultado gravado em {args.out}")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
