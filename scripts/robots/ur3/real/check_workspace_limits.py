#!/usr/bin/env python3
"""Verifica uma trajetoria contra o tampo da mesa e o plano traseiro; nao envia movimento.

Frame: base_link (+X lado do Kinect, +Y frente do robo, Z para cima, Z=0 no tampo).
Regra 1: nenhum ponto sobre o tampo (Y <= TABLE_Y_MAX) pode ficar abaixo de Z=0.
Regra 2: nenhum ponto pode passar do plano vertical Y = BACK_Y (computador, pendant e
atras do robo). A base fixa e ignorada; a garra e uma caixa conservadora do datasheet.
"""

import argparse
import math
import struct
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np

BASE_RADIUS = 0.064                  # ficha oficial do UR3: fixacao de 128 mm
TABLE_Y_MAX = BASE_RADIUS + 0.03     # tampo ate ~3 cm a frente da borda da base
BACK_Y = -BASE_RADIUS                # plano traseiro tangente a borda traseira da base
GRIPPER_HALF_WIDTH = 0.0745          # RG2: 149 mm
GRIPPER_LENGTH = 0.213               # RG2: 213 mm a partir do flange
IGNORED_LINKS = {"base_link", "base_link_inertia"}


def rotation(axis, angle):
    axis = np.asarray(axis, dtype=float)
    axis = axis / np.linalg.norm(axis)
    x, y, z = axis
    cross = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + math.sin(angle) * cross + (1 - math.cos(angle)) * (cross @ cross)


def pose(node):
    result = np.eye(4)
    if node is not None:
        result[:3, 3] = [float(v) for v in node.get("xyz", "0 0 0").split()]
        roll, pitch, yaw = (float(v) for v in node.get("rpy", "0 0 0").split())
        result[:3, :3] = rotation([0, 0, 1], yaw) @ rotation([0, 1, 0], pitch) @ rotation([1, 0, 0], roll)
    return result


def load_urdf(description, mesh_root="/opt/ros/humble/share/ur_description/"):
    """Retorna (cadeia de juntas a partir de world, malhas de colisao por elo)."""
    root = ET.fromstring(description)
    joints = root.findall("joint")
    chain, known = [], {"world"}
    while len(chain) < len(joints):
        before = len(chain)
        for joint in joints:
            if joint not in chain and joint.find("parent").get("link") in known:
                chain.append(joint)
                known.add(joint.find("child").get("link"))
        if len(chain) == before:
            raise RuntimeError("Arvore de juntas do URDF desconexa.")
    meshes = {}
    dtype = np.dtype([("normal", "<f4", (3,)), ("vertices", "<f4", (3, 3)), ("attr", "<u2")])
    for link in root.findall("link"):
        name = link.get("name")
        collision = link.find("collision")
        if name in IGNORED_LINKS or collision is None:
            continue
        mesh = collision.find("geometry/mesh")
        if mesh is None:
            raise RuntimeError(f"Geometria de colisao inesperada em {name}.")
        path = mesh.get("filename").replace("package://ur_description/", mesh_root)
        with open(path, "rb") as file:
            data = file.read()
        count = struct.unpack_from("<I", data, 80)[0]
        if len(data) != 84 + 50 * count:
            raise RuntimeError(f"STL binario invalido: {path}")
        vertices = np.frombuffer(data, dtype=dtype, offset=84, count=count)["vertices"].astype(float)
        scale = [float(v) for v in mesh.get("scale", "1 1 1").split()]
        meshes[name] = (vertices * scale, pose(collision.find("origin")))
    return chain, meshes


def link_transforms(chain, joint_values):
    transforms = {"world": np.eye(4)}
    for joint in chain:
        transform = pose(joint.find("origin"))
        kind = joint.get("type")
        if kind in ("revolute", "continuous"):
            axis = joint.find("axis")
            xyz = [float(v) for v in axis.get("xyz", "1 0 0").split()] if axis is not None else [1, 0, 0]
            motion = np.eye(4)
            motion[:3, :3] = rotation(xyz, joint_values[joint.get("name")])
            transform = transform @ motion
        elif kind != "fixed":
            raise RuntimeError(f"Tipo de junta inesperado: {kind}")
        transforms[joint.find("child").get("link")] = transforms[joint.find("parent").get("link")] @ transform
    return transforms


def gripper_triangles():
    """Pontos da caixa da RG2 no frame tool0, como triangulos degenerados."""
    xs = np.linspace(-GRIPPER_HALF_WIDTH, GRIPPER_HALF_WIDTH, 16)
    zs = np.linspace(0.0, GRIPPER_LENGTH, 22)
    points = np.array([[x, y, z] for x in xs for y in xs for z in zs])
    return points[:, None, :].repeat(3, axis=1)


def table_clearance(triangles, y_max=TABLE_Y_MAX):
    """Menor Z sobre o tampo, incluindo cruzamentos das arestas com o plano Y=y_max."""
    result = math.inf
    inside = triangles[:, :, 1] <= y_max
    if np.any(inside):
        result = float(triangles[:, :, 2][inside].min())
    for a, b in ((0, 1), (1, 2), (2, 0)):
        u, v = triangles[:, a, :], triangles[:, b, :]
        crossing = ((u[:, 1] < y_max) & (v[:, 1] > y_max)) | ((v[:, 1] < y_max) & (u[:, 1] > y_max))
        if np.any(crossing):
            u, v = u[crossing], v[crossing]
            fraction = (y_max - u[:, 1]) / (v[:, 1] - u[:, 1])
            result = min(result, float((u[:, 2] + fraction * (v[:, 2] - u[:, 2])).min()))
    return result


def check_trajectory(trajectory, joint_names, description, table_margin=0.02, back_margin=0.005,
                     mesh_root="/opt/ros/humble/share/ur_description/"):
    """Retorna folgas minimas e lista de violacoes das duas restricoes."""
    chain, meshes = load_urdf(description, mesh_root)
    bodies = dict(meshes)
    bodies["gripper_box"] = (gripper_triangles(), np.eye(4))
    worst = {name: {"table": math.inf, "back": math.inf} for name in bodies}
    for step in trajectory:
        transforms = link_transforms(chain, dict(zip(joint_names, step["positions"])))
        for name, (triangles, origin) in bodies.items():
            frame = transforms["tool0"] if name == "gripper_box" else transforms[name] @ origin
            world = triangles @ frame[:3, :3].T + frame[:3, 3]
            worst[name]["table"] = min(worst[name]["table"], table_clearance(world))
            worst[name]["back"] = min(worst[name]["back"], float(world[:, :, 1].min()) - BACK_Y)
    violations = []
    for name, value in worst.items():
        if value["table"] < table_margin:
            violations.append(f"{name}: folga ao tampo {value['table']:.4f} m < {table_margin:.3f} m")
        if value["back"] < back_margin:
            violations.append(f"{name}: folga ao plano traseiro {value['back']:.4f} m < {back_margin:.3f} m")
    return worst, violations


def receive_description(node, timeout=10.0):
    """Recebe o URDF ativo de /robot_description (rclpy precisa estar inicializado)."""
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String

    received = []
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
    subscription = node.create_subscription(
        String, "/robot_description", lambda msg: received.append(msg.data), qos)
    try:
        deadline = time.monotonic() + timeout
        while not received and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_subscription(subscription)
    if not received:
        raise RuntimeError(f"Nao foi possivel receber /robot_description em {timeout:g} segundos.")
    return received[0]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--hand", type=float, nargs=3, required=True, metavar=("X", "Y", "Z"),
                        help="alvo em metros no frame base")
    parser.add_argument("--joints", type=float, nargs=6, required=True, help="juntas iniciais (rad)")
    parser.add_argument("--table-margin", type=float, default=0.02)
    parser.add_argument("--back-margin", type=float, default=0.005)
    args = parser.parse_args()

    import rclpy
    from plan_hand_readonly import UR3AutonomousController, plan

    rclpy.init()
    node = rclpy.create_node("ur3_workspace_check")
    try:
        description = receive_description(node)
        controller = UR3AutonomousController()
        _, _, trajectory, _ = plan(controller, np.array(args.hand), args.joints)
        worst, violations = check_trajectory(trajectory, controller.joint_names, description,
                                             args.table_margin, args.back_margin)
    finally:
        node.destroy_node()
        rclpy.shutdown()

    print(f"{len(trajectory)} amostras; tampo Y<={TABLE_Y_MAX:.3f} m; plano traseiro Y={BACK_Y:.3f} m")
    for name, value in worst.items():
        print(f"{name}: folga tampo {value['table']:.4f} m, folga plano traseiro {value['back']:.4f} m")
    print("Nao inclui cabos, adaptadores, computador/pendant nem interpolacao entre amostras.")
    if violations:
        print("REPROVADO:")
        for item in violations:
            print(" -", item)
        sys.exit(1)
    print("APROVADO nas restricoes modeladas.")


if __name__ == "__main__":
    try:
        main()
    except (RuntimeError, ValueError) as exc:
        print(f"ERRO: {exc}", file=sys.stderr)
        sys.exit(1)
