#!/usr/bin/env python3
"""Anima um modelo isolado no RViz; nao envia comandos ao robo."""

import bisect
import os
import subprocess
import tempfile
import time
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TransformStamped
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster
import yaml

from visualize_recorded_plan import UR3AutonomousController, parse_plan_arguments, plan


GHOST_TOPIC = "/ur3_plan_readonly/ghost_joint_states"
GHOST_DESCRIPTION = "/ur3_plan_readonly/ghost_description"
FRAME_PREFIX = "ur3_ghost/"


def anchor_link(description):
    root = ET.fromstring(description)
    links = {link.get("name") for link in root.findall("link")}
    joints = root.findall("joint")
    children = {joint.find("child").get("link") for joint in joints
                if joint.find("child") is not None}
    roots = links - children
    if roots == {"base_link"}:
        return "base_link"
    if roots == {"world"}:
        for joint in joints:
            parent, child = joint.find("parent"), joint.find("child")
            if (parent is not None and child is not None
                    and parent.get("link") == "world"
                    and child.get("link") == "base_link"
                    and joint.get("type") == "fixed"):
                origin = joint.find("origin")
                if origin is None or all(
                    [float(value) for value in origin.get(axis, "0 0 0").split()]
                    == [0.0, 0.0, 0.0] for axis in ("xyz", "rpy")
                ):
                    return "world"
    raise RuntimeError("URDF sem raiz base_link ou ligacao fixa identidade world -> base_link.")


def trajectory_index(trajectory, elapsed, pause=2.0):
    times = [p["time_from_start"]["sec"] + p["time_from_start"]["nanosec"] * 1e-9
             for p in trajectory]
    if not times or times[-1] <= 0 or pause < 0:
        raise ValueError("Trajetoria ou pausa invalidas.")
    phase = elapsed % (times[-1] + pause)
    return min(bisect.bisect_right(times, phase) - 1, len(times) - 1)


class GhostAnimator(Node):
    def __init__(self, names, trajectory):
        super().__init__("ur3_ghost_animator")
        self.names = names
        self.trajectory = trajectory
        self.description = None
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/robot_description", self.receive_description, qos)
        self.publisher = self.create_publisher(JointState, GHOST_TOPIC, 10)
        self.static = StaticTransformBroadcaster(self)

        self.start_time = time.monotonic()
        self.create_timer(0.05, self.animate)

    def connect_base(self):
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = "base_link"
        transform.child_frame_id = FRAME_PREFIX + anchor_link(self.description)
        transform.transform.rotation.w = 1.0
        self.static.sendTransform(transform)

    def receive_description(self, msg):
        self.description = msg.data

    def animate(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.names
        msg.position = self.trajectory[trajectory_index(
            self.trajectory, time.monotonic() - self.start_time)]["positions"]
        self.publisher.publish(msg)


def main():
    hand, joints = parse_plan_arguments()
    controller = UR3AutonomousController()
    _, _, trajectory, _ = plan(controller, hand, joints)
    rclpy.init()
    node = GhostAnimator(controller.joint_names, trajectory)
    process = None
    config_path = None
    try:
        deadline = time.monotonic() + 10
        while node.description is None and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if not node.description:
            raise RuntimeError("Nao foi possivel receber /robot_description em 10 segundos.")
        node.connect_base()

        config = {"/**": {"ros__parameters": {
            "robot_description": node.description,
            "frame_prefix": FRAME_PREFIX,
            "publish_frequency": 30.0,
        }}}
        with tempfile.NamedTemporaryFile(mode="w", suffix=".yaml", delete=False) as file:
            config_path = file.name
            yaml.safe_dump(config, file)
        executable = os.path.join(get_package_prefix("robot_state_publisher"),
                                  "lib", "robot_state_publisher", "robot_state_publisher")
        process = subprocess.Popen([
            executable, "--ros-args", "-r", "__node:=ur3_ghost_state_publisher",
            "-r", "joint_states:=" + GHOST_TOPIC,
            "-r", "robot_description:=" + GHOST_DESCRIPTION,
            "--params-file", config_path,
        ])
        node.start_time = time.monotonic()
        print(f"Modelo isolado: {GHOST_DESCRIPTION}, TF Prefix: ur3_ghost", flush=True)
        print(f"Alvo em base: {hand.tolist()}; juntas iniciais: {joints}", flush=True)
        print("Animacao ciclica do plano calculado; nao envia movimento. Ctrl+C para sair.", flush=True)
        print("Confira se a garra aparece no modelo; geometria ausente nao e avaliada.", flush=True)
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            if process.poll() is not None:
                raise RuntimeError(f"robot_state_publisher isolado terminou: {process.returncode}")
    except KeyboardInterrupt:
        pass
    finally:
        if process is not None and process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        if config_path is not None:
            os.unlink(config_path)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    try:
        main()
    except RuntimeError as exc:
        print(f"ERRO: {exc}", flush=True)
        raise SystemExit(1)
