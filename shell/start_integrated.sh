#!/usr/bin/env bash

set -u
set -o pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT" || exit 1

mode=dev
use_agy=0
for arg in "$@"; do
    case "$arg" in
        --prod) mode=prod ;;
        --agy) use_agy=1 ;;
        -h|--help)
            echo "Uso: $0 [--prod] [--agy]"
            echo "Inicia Kinect, driver UR3, rosbridge e MCP; --agy inicia o Antigravity."
            exit 0
            ;;
        *) echo "Argumento desconhecido: $arg" >&2; exit 2 ;;
    esac
done

service="kinect-$mode"
image=ros2-kinect-humble:latest
if [[ "$mode" == prod ]]; then
    image=ros2-kinect-humble:prod
fi
compose=(docker compose -f "$ROOT/docker-compose.yml" --profile "$service")
services=(ros-mcp-server rosbridge "$service")

for cmd in docker ros2; do
    if [[ "$cmd" == ros2 ]]; then
        [[ -r /opt/ros/humble/setup.bash ]] || { echo "ROS 2 Humble não encontrado em /opt/ros/humble." >&2; exit 1; }
        bash -c 'source /opt/ros/humble/setup.bash && command -v ros2 >/dev/null' || {
            echo "Comando ros2 indisponível após carregar o ROS 2 Humble." >&2; exit 1;
        }
    elif ! command -v "$cmd" >/dev/null; then
        echo "Comando ausente: $cmd" >&2; exit 1
    fi
done
if (( use_agy )) && ! command -v agy >/dev/null; then
    echo "Comando agy não encontrado." >&2; exit 1
fi
if [[ ! -d /dev/bus/usb ]]; then
    echo "Diretório /dev/bus/usb indisponível; conecte o Kinect." >&2; exit 1
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
if [[ ! "$ROS_DOMAIN_ID" =~ ^(0|[1-9][0-9]{0,2})$ ]] || (( ROS_DOMAIN_ID > 232 )); then
    echo "ROS_DOMAIN_ID deve ser um inteiro entre 0 e 232." >&2; exit 1
fi
if ! docker info >/dev/null; then
    echo "Docker indisponível ou sem permissão para este usuário." >&2; exit 1
fi
if ! "${compose[@]}" config --quiet; then
    echo "Configuração Docker Compose inválida." >&2; exit 1
fi
for required_image in "$image"; do
    if ! docker image inspect "$required_image" >/dev/null 2>&1; then
        echo "Imagem $required_image ausente. Construa-a conforme o README." >&2; exit 1
    fi
done
if ! existing=$(docker ps -a --format '{{.Names}}'); then
    echo "Não foi possível consultar os contêineres existentes." >&2; exit 1
fi
for name in ros-mcp-server rosbridge ros2-kinect ros2-kinect-prod; do
    if grep -Fxq -- "$name" <<< "$existing"; then
        echo "Contêiner '$name' já existe. Encerre-o ou remova-o manualmente antes de continuar." >&2
        exit 1
    fi
done

started=0
driver_pid=
cleanup() {
    local status=$?
    trap - EXIT INT TERM
    if [[ -n "$driver_pid" ]]; then
        kill -TERM "$driver_pid" 2>/dev/null || true
        wait "$driver_pid" 2>/dev/null || true
    fi
    if (( started )); then
        echo "Encerrando os serviços iniciados por esta sessão..."
        "${compose[@]}" stop "${services[@]}" || { echo "Falha ao parar serviços." >&2; status=1; }
        "${compose[@]}" rm -f "${services[@]}" || { echo "Falha ao remover serviços." >&2; status=1; }
    fi
    exit "$status"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

started=1
if ! "${compose[@]}" up -d --no-build "${services[@]}"; then
    echo "Falha ao iniciar os serviços." >&2; exit 1
fi
echo "Iniciando o driver UR3 real (192.168.1.102)..."
bash -c 'source /opt/ros/humble/setup.bash && exec ros2 launch ur_robot_driver ur_control.launch.py ur_type:=ur3 robot_ip:=192.168.1.102 launch_rviz:=true' &
driver_pid=$!

echo "Contêineres iniciados; o Kinect pode ainda estar compilando."
echo "Acompanhe: docker compose --profile $service logs -f $service"
echo "Confira os tópicos e a calibração antes de qualquer movimento. Ctrl+C encerra esta sessão."
if (( use_agy )); then
    agy --agent ur3-lab-agent
else
    if ! wait "$driver_pid"; then
        echo "O driver UR3 foi encerrado com erro." >&2
        exit 1
    fi
fi
