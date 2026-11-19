#!/usr/bin/env python3
"""Planeja o TCP ate um ponto final fixo estimado e, so com --execute, executa no UR3 real.

O ponto final padrao e DEFAULT_TARGET (fixo e estimado). Use --hand X Y Z para outro
ponto fixo ou --capture-hand para capturar a mao direita pelo Kinect.
Sem --execute apenas simula e verifica as restricoes. Com --execute, exige confirmacao
digitada e confere se o robo ainda esta na pose usada no planejamento. Ctrl+C cancela
o goal da action. O botao de parada do pendant continua sendo a protecao primaria.
"""

import argparse
import asyncio
import math
import sys
import time
import uuid

import numpy as np
import rclpy

from check_workspace_limits import BACK_Y, TABLE_Y_MAX, check_trajectory, receive_description
from plan_hand_readonly import ReadOnlySnapshot, UR3AutonomousController, fresh, joint_positions, plan

START_TOLERANCE = 0.02   # rad, entre a pose planejada e a pose no momento da execucao
FINAL_TOLERANCE = 0.02   # rad, entre a pose final medida e o alvo calculado
REACHED_TOLERANCE = 0.01  # rad, para considerar o alvo alcancado no modo topic

# Ponto final FIXO e estimado do TCP, em metros, no frame `base` do driver do UR3
# (validado no robo real em 2026-11-14, partindo da pose home). Atencao: `base` e
# `base_link` diferem por uma rotacao de 180 graus em Z (X_base = -X_base_link,
# Y_base = -Y_base_link). Eixos de `base`:
#   X (-0,129 m)  LATERAL: negativo = 12,9 cm para a DIREITA do robo (o lado do
#                 Kinect); positivo seria para a esquerda.
#   Y (-0,6173 m) FRENTE:  negativo = a frente do robo; 61,7 cm da base, a area
#                 livre a frente da mesa. Mais negativo = mais longe.
#   Z (0,413 m)   ALTURA:  acima do plano da base/tampo da mesa (Z=0).
# Em base_link o mesmo ponto e (+0,129; +0,6173; 0,413).
DEFAULT_TARGET = (-0.129, -0.6173, 0.413)


def start_matches(current, planned, tolerance=START_TOLERANCE):
    current, planned = np.asarray(current, dtype=float), np.asarray(planned, dtype=float)
    if current.shape != planned.shape or not np.all(np.isfinite(current)):
        return False
    return bool(np.max(np.abs(current - planned)) <= tolerance)


def standoff_target(tcp_start, hand, standoff):
    """Alvo a `standoff` metros antes da mao, sobre a reta TCP inicial -> mao."""
    tcp_start, hand = np.asarray(tcp_start, dtype=float), np.asarray(hand, dtype=float)
    if standoff < 0 or not math.isfinite(standoff):
        raise ValueError("--standoff deve ser finito e nao negativo.")
    distance = np.linalg.norm(hand - tcp_start)
    if standoff == 0:
        return hand
    if distance <= standoff:
        raise ValueError(f"A mao esta a {distance:.3f} m do TCP, nao ha como parar {standoff:.3f} m antes.")
    return hand - (hand - tcp_start) / distance * standoff


def collect(node, names, fixed_hand, countdown, timeout):
    start = time.monotonic()
    deadline = start + countdown + timeout
    last_error = "Nenhuma amostra recebida."
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        if time.monotonic() < start + countdown:
            continue
        try:
            if fixed_hand is None:
                user_id, frame, hand, q = node.snapshot(names)
                return q, hand, f"usuario {user_id} ({frame})"
            now_ns = node.get_clock().now().nanoseconds
            if node.joints is None or not fresh(node.joints.header.stamp, now_ns):
                raise RuntimeError("Sem telemetria recente de juntas.")
            return joint_positions(node.joints, names), np.array(fixed_hand), "ponto fixo"
        except (RuntimeError, ValueError) as exc:
            last_error = str(exc)
    raise RuntimeError(f"Tempo esgotado: {last_error}")


def read_speed_scale(node, timeout=5.0):
    """Escala efetiva de velocidade (fracao 0-1) de /speed_scaling_state_broadcaster/speed_scaling."""
    from std_msgs.msg import Float64
    values = []
    subscription = node.create_subscription(
        Float64, "/speed_scaling_state_broadcaster/speed_scaling", lambda msg: values.append(msg.data), 10)
    try:
        deadline = time.monotonic() + timeout
        while not values and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_subscription(subscription)
    if not values:
        raise RuntimeError("Nao foi possivel ler a escala de velocidade do robo.")
    scale = values[-1] / 100.0
    if not math.isfinite(scale) or not 0.01 <= scale <= 1.0:
        raise RuntimeError(f"Escala de velocidade invalida ou muito baixa: {values[-1]}%.")
    return scale


def execution_limit(seconds, scale):
    """Tempo maximo de espera: a trajetoria e esticada pela escala de velocidade."""
    return seconds / scale * 1.5 + 10.0


async def hold_position(controller):
    """Parada por trajetoria de manter posicao, que substitui a trajetoria em andamento."""
    if not controller.connected or controller.current_joints is None:
        return False
    point = {"positions": list(controller.current_joints), "velocities": [0.0] * 6,
             "time_from_start": {"sec": 1, "nanosec": 0}}
    await controller.publish_trajectory([point])
    return True


async def run_topic(controller, trajectory, target_q, limit):
    """Publica a trajetoria e acompanha a telemetria ate o alvo; sem resultado do controlador."""
    await controller.publish_trajectory(trajectory)
    start = time.monotonic()
    next_report = 5.0
    try:
        while time.monotonic() - start < limit:
            await asyncio.sleep(0.2)
            elapsed = time.monotonic() - start
            if not controller.connected:
                raise RuntimeError("Telemetria perdida durante a execucao.")
            error = float(np.max(np.abs(np.asarray(controller.current_joints) - np.asarray(target_q))))
            if elapsed >= next_report:
                print(f"  {elapsed:.0f} s, maior erro de junta ao alvo: {error:.3f} rad", flush=True)
                next_report += 5.0
            if elapsed > 2.0 and error <= REACHED_TOLERANCE:
                return
        raise RuntimeError(f"Tempo esgotado ({limit:.0f} s) sem alcancar o alvo.")
    except (asyncio.CancelledError, RuntimeError):
        stopped = await hold_position(controller)
        await asyncio.sleep(0.5)
        print("PARADA SOLICITADA (manter posicao)." if stopped else "NAO FOI POSSIVEL enviar parada; use o botao.",
              flush=True)
        raise


async def execute(controller, trajectory, planned_q, target_q, transport, limit):
    await controller.connect()
    if not controller.connected:
        raise RuntimeError("Nao foi possivel conectar ao rosbridge em ws://localhost:9090.")
    goal_id = f"ur3_hand_{uuid.uuid4().hex[:12]}"
    try:
        await asyncio.sleep(1.0)
        current = await controller.fetch_current_state()
        if not start_matches(current, planned_q):
            raise RuntimeError("O robo nao esta mais na pose usada no planejamento; replaneje.")
        print(f"ENVIANDO TRAJETORIA AO ROBO REAL (via {transport}, limite {limit:.0f} s). "
              "Ctrl+C cancela; mantenha a mao no botao de parada.", flush=True)
        if transport == "topic":
            await run_topic(controller, trajectory, target_q, limit)
        else:
            try:
                result = await controller.send_trajectory_action(trajectory, timeout=limit, goal_id=goal_id)
            except asyncio.CancelledError:
                await controller.cancel_trajectory_action(goal_id)
                await asyncio.sleep(0.5)
                print("CANCELAMENTO SOLICITADO. Confirme no robo/pendant que ele parou.", flush=True)
                raise
            if not result["success"]:
                await controller.cancel_trajectory_action(goal_id)
                await asyncio.sleep(0.5)
                raise RuntimeError(
                    f"Execucao nao concluida com sucesso: {result.get('error') or result.get('result')}")
        await asyncio.sleep(0.5)
        final = await controller.fetch_current_state()
        error = float(np.max(np.abs(np.asarray(final) - np.asarray(target_q))))
        print(f"Execucao concluida. Maior erro de junta ao alvo: {error:.4f} rad.", flush=True)
        if error > FINAL_TOLERANCE:
            raise RuntimeError("A pose final medida difere do alvo calculado.")
    finally:
        await controller.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--hand", type=float, nargs=3, metavar=("X", "Y", "Z"),
                        help="ponto final fixo em metros no frame base (padrao: DEFAULT_TARGET)")
    parser.add_argument("--capture-hand", action="store_true",
                        help="capturar a mao direita pelo Kinect em vez de usar um ponto fixo")
    parser.add_argument("--countdown", type=float, default=5.0, help="espera antes de capturar (s)")
    parser.add_argument("--timeout", type=float, default=10.0, help="tempo maximo para obter dados (s)")
    parser.add_argument("--standoff", type=float, default=0.0, help="parar a esta distancia antes da mao (m)")
    parser.add_argument("--table-margin", type=float, default=0.02)
    parser.add_argument("--back-margin", type=float, default=0.005)
    parser.add_argument("--execute", action="store_true", help="enviar ao robo real apos confirmacao")
    parser.add_argument("--transport", choices=("action", "topic"), default="topic",
                        help="topic (padrao): publica a trajetoria e acompanha pela telemetria; "
                             "action: exige control_msgs no rosbridge")
    args = parser.parse_args()
    for name in ("countdown", "timeout", "standoff", "table_margin", "back_margin"):
        value = getattr(args, name)
        if not math.isfinite(value) or value < 0:
            parser.error(f"--{name.replace('_', '-')} deve ser finito e nao negativo")
    if args.timeout == 0:
        parser.error("--timeout deve ser positivo")
    if args.hand is not None and not all(math.isfinite(v) for v in args.hand):
        parser.error("--hand deve conter valores finitos")
    if args.hand is not None and args.capture_hand:
        parser.error("--hand e --capture-hand sao mutuamente exclusivos")
    fixed_target = None if args.capture_hand else (args.hand or DEFAULT_TARGET)

    rclpy.init()
    node = ReadOnlySnapshot()
    controller = UR3AutonomousController()
    try:
        description = receive_description(node)
        scale = read_speed_scale(node)
        print("Posicione a mao direita; ela deve ser retirada do alcance antes da execucao."
              if fixed_target is None else f"Usando o ponto fixo {list(fixed_target)} (frame base).", flush=True)
        q, hand, source = collect(node, controller.joint_names, fixed_target, args.countdown, args.timeout)
        tcp_start = controller.forward_kinematics_tcp(q)[:3, 3]
        goal = standoff_target(tcp_start, hand, args.standoff)
        _, target_q, trajectory, error = plan(controller, goal, q)
        worst, violations = check_trajectory(trajectory, controller.joint_names, description,
                                             args.table_margin, args.back_margin)
    finally:
        node.destroy_node()
        rclpy.shutdown()

    seconds = trajectory[-1]["time_from_start"]["sec"] + trajectory[-1]["time_from_start"]["nanosec"] * 1e-9
    print(f"Alvo: {source}; mao em base (m): {np.round(hand, 4).tolist()}")
    print(f"TCP inicial (m): {np.round(tcp_start, 4).tolist()}; alvo do TCP (m): {np.round(goal, 4).tolist()}")
    print(f"Juntas iniciais (rad): {np.round(q, 4).tolist()}")
    print(f"Juntas finais (rad): {np.round(target_q, 4).tolist()}")
    print(f"Trajetoria: {len(trajectory)} pontos, {seconds:.2f} s a 100%; erro FK {error:.6f} m")
    limit = execution_limit(seconds, scale)
    print(f"Escala de velocidade {scale * 100:.0f}%: duracao estimada {seconds / scale:.0f} s "
          f"(limite de espera {limit:.0f} s)")
    print(f"Restricoes: tampo Y<={TABLE_Y_MAX:.3f} m com Z>={args.table_margin:.3f} m; "
          f"plano traseiro Y>={BACK_Y + args.back_margin:.3f} m")
    for name, value in worst.items():
        print(f"  {name}: folga tampo {value['table']:.4f} m, folga plano traseiro {value['back']:.4f} m")
    if violations:
        print("REPROVADO pelas restricoes modeladas; nada sera enviado:")
        for item in violations:
            print(" -", item)
        sys.exit(1)
    print("APROVADO nas restricoes modeladas (sem cabos, adaptadores, computador/pendant).")
    if not args.execute:
        print("SIMULACAO: nenhum comando foi enviado. Use --execute para executar.")
        return

    print("ATENCAO: a ferramenta ira ate a posicao calculada da mao. Mantenha todos fora do alcance.")
    try:
        answer = input("Digite EXECUTAR para enviar ao robo real (outra resposta cancela): ")
    except EOFError:
        answer = ""
    if answer.strip() != "EXECUTAR":
        print("Cancelado; nada foi enviado.")
        return
    try:
        asyncio.run(execute(controller, trajectory, q, target_q, args.transport, limit))
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    try:
        main()
    except (RuntimeError, ValueError) as exc:
        sys.stdout.flush()
        print(f"ERRO: {exc}", file=sys.stderr)
        sys.exit(1)
