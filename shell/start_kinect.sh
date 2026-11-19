#!/bin/bash

# ==========================================
# Orquestrador ROS2 Kinect/NiTE2
# ==========================================
# Terminal 1: sobe o contêiner principal (docker run) e já builda + roda o
#             rastreador e tf manual base_link->k1. Um Ctrl+C
#             nesse terminal para ambos, mantendo o container
#             de pé com um shell interativo — dê "exit" nele (ou rode
#             "docker stop ros2-kinect" em outro terminal) para encerrar
#             o container de verdade.
# Terminal 2: entra no MESMO contêiner (docker exec) e abre o visualizador
#             de imagem (rqt_image_view) assim que o nó estiver de pé.
# Quando o contêiner é efetivamente encerrado, os dois terminais se fecham
# sozinhos automaticamente.

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(dirname "$SCRIPT_DIR")"
CONTAINER_NAME="ros2-kinect"
IMAGE_NAME="ros2-kinect-humble:latest"

echo "📂 Diretório de trabalho ajustado para: $PROJECT_ROOT"
cd "$PROJECT_ROOT" || exit 1

echo "🖥️  Liberando acesso gráfico (X11) para o Docker..."
xhost +local:root

# Remove um contêiner parado com o mesmo nome, para não travar o "docker run --name"
if docker ps -a --format '{{.Names}}' | grep -qw "$CONTAINER_NAME"; then
    echo "⚠️  Removendo contêiner '$CONTAINER_NAME' preexistente..."
    docker rm -f "$CONTAINER_NAME" >/dev/null
fi

# Sequência rodada DENTRO do contêiner principal: entra no workspace, compila
# os pacotes e sobe o rastreador e a tf manual. "set -m" coloca o launch em seu
# próprio grupo de processos, então um Ctrl+C no terminal para ambos, não
# o container. O "; exec bash" final garante que, mesmo com o nó encerrado
# (por Ctrl+C ou erro de build), o container continue de pé com um shell
# interativo até o usuário dar "exit" ou parar o container de fora.
TRACKER_CMD="set -m; cd /ros2_ws && source /opt/ros/humble/setup.bash && colcon build --symlink-install && source /ros2_ws/install/setup.bash && ros2 launch ros2_kinect_openni tracker_with_manual_tf.launch.py; exec bash"

# Sequência rodada DENTRO do mesmo contêiner (via docker exec) para visualizar
# a imagem publicada pelo nó de rastreamento.
VIEWER_CMD="source /opt/ros/humble/setup.bash && source /ros2_ws/install/setup.bash && ros2 run rqt_image_view rqt_image_view /k1_image"

# DDS so com UDP (docker/fastdds_udp.xml): sem isso, o container nao troca tf com o driver do UR3 do host.
RUN_CMD="docker run -it --rm --name $CONTAINER_NAME --privileged --network host -e DISPLAY=$DISPLAY -e FASTRTPS_DEFAULT_PROFILES_FILE=/etc/fastdds_udp.xml -v $PROJECT_ROOT/docker/fastdds_udp.xml:/etc/fastdds_udp.xml:ro -v /tmp/.X11-unix:/tmp/.X11-unix:rw -v /dev/bus/usb:/dev/bus/usb -v $PROJECT_ROOT/ros2_ws/src:/ros2_ws/src $IMAGE_NAME bash -c \"$TRACKER_CMD\""
EXEC_CMD="docker exec -it $CONTAINER_NAME bash -c \"$VIEWER_CMD\""

# Fechar a janela (ou matar o processo) do Terminal 1 nem sempre para o
# container de fato — o "docker run -it" pode continuar rodando "invisível"
# em segundo plano. O trap abaixo garante um "docker stop" explícito sempre
# que este shell terminar (janela fechada, Ctrl+C, ou o comando acabar),
# para que o "docker wait" mais abaixo realmente destrave e feche o Terminal 2.
STOP_ON_EXIT="trap 'docker stop $CONTAINER_NAME >/dev/null 2>&1' EXIT; trap 'docker stop $CONTAINER_NAME >/dev/null 2>&1; exit 1' HUP INT TERM"

echo "🤖 Preparando ambiente com dockers..."
# Sem "exec bash" ao final: quando o container for encerrado ("exit" dado
# dentro dele, ou "docker stop" externo), o "docker run" retorna e esta
# janela (Terminal 1) se fecha sozinha.
gnome-terminal -- bash -ic "$STOP_ON_EXIT; $RUN_CMD"

echo "⏳ Aguardando o contêiner '$CONTAINER_NAME' iniciar..."
until docker ps --format '{{.Names}}' | grep -qw "$CONTAINER_NAME"; do
    sleep 1
done

echo "⏳ Aguardando a compilação (colcon build de todo o workspace) antes de abrir o visualizador..."
sleep 60

# Sem "exec bash" ao final: quando o contêiner do Terminal 1 for encerrado,
# este processo também morre e a janela se fecha sozinha.
gnome-terminal -- bash -ic "$EXEC_CMD"

echo "✅ Ambos os terminais foram lançados."
echo "🔗 Aguardando o contêiner '$CONTAINER_NAME' para encerrar o segundo terminal quando o primeiro for fechado..."
docker wait "$CONTAINER_NAME" >/dev/null 2>&1

echo "🛑 Contêiner '$CONTAINER_NAME' encerrado. Finalizando o visualizador (Terminal 2), se ainda estiver aberto..."
pkill -f "docker exec -it $CONTAINER_NAME" 2>/dev/null

echo "✅ Ambiente encerrado com segurança."