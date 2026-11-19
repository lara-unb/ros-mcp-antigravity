#!/bin/bash

# ==========================================
# Orquestrador ROS2 Kinect/NiTE2 — modo PRODUÇÃO
# ==========================================
# Variante de start_kinect.sh para a imagem "runtime" (build com
# `docker compose --profile kinect-prod build kinect-prod`): sem
# toolchain de build, roda o nó já compilado direto, sem "colcon build" nem
# volume de src/ montado.
#
# Terminal 1: sobe o contêiner principal (docker run) e já roda o nó de
#             rastreamento (nite2_tracker). Um Ctrl+C nesse terminal mata só
#             o nó, mantendo o container de pé com um shell interativo — dê
#             "exit" nele (ou rode "docker stop ros2-kinect-prod" em outro
#             terminal) para encerrar o container de verdade.
# Terminal 2: entra no MESMO contêiner (docker exec) e abre o visualizador
#             de imagem (rqt_image_view) assim que o nó estiver de pé.
# Quando o contêiner é efetivamente encerrado, os dois terminais se fecham
# sozinhos automaticamente.

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(dirname "$SCRIPT_DIR")"
CONTAINER_NAME="ros2-kinect-prod"
IMAGE_NAME="ros2-kinect-humble:prod"

echo "📂 Diretório de trabalho ajustado para: $PROJECT_ROOT"
cd "$PROJECT_ROOT" || exit 1

echo "🖥️  Liberando acesso gráfico (X11) para o Docker..."
xhost +local:root

# Remove um contêiner parado com o mesmo nome, para não travar o "docker run --name"
if docker ps -a --format '{{.Names}}' | grep -qw "$CONTAINER_NAME"; then
    echo "⚠️  Removendo contêiner '$CONTAINER_NAME' preexistente..."
    docker rm -f "$CONTAINER_NAME" >/dev/null
fi

# Sequência rodada DENTRO do contêiner principal: o entrypoint da imagem já
# sourceia ROS 2 e o workspace instalado, então aqui só falta subir o nó.
# "set -m" coloca o "ros2 run" em seu próprio grupo de processos, então um
# Ctrl+C no terminal mata só o nó, não o container. O "; exec bash" final
# garante que, mesmo com o nó encerrado (por Ctrl+C ou erro), o container
# continue de pé com um shell interativo até o usuário dar "exit" ou parar
# o container de fora.
TRACKER_CMD="set -m; ros2 run ros2_kinect_openni nite2_tracker; exec bash"

# Sequência rodada DENTRO do mesmo contêiner (via docker exec) para visualizar
# a imagem publicada pelo nó de rastreamento. "docker exec" não passa pelo
# entrypoint da imagem, por isso sourceia o ambiente manualmente aqui.
VIEWER_CMD="source /opt/ros/humble/setup.bash && source /ros2_ws/install/setup.bash && ros2 run rqt_image_view rqt_image_view /k1_image"

# Sem "-v .../src:/ros2_ws/src": a imagem de produção já traz o workspace
# compilado (/ros2_ws/install), não há nada para montar/recompilar aqui.
RUN_CMD="docker run -it --rm --name $CONTAINER_NAME --privileged --network host -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix:rw -v /dev/bus/usb:/dev/bus/usb $IMAGE_NAME bash -c \"$TRACKER_CMD\""
EXEC_CMD="docker exec -it $CONTAINER_NAME bash -c \"$VIEWER_CMD\""

# Fechar a janela (ou matar o processo) do Terminal 1 nem sempre para o
# container de fato — o "docker run -it" pode continuar rodando "invisível"
# em segundo plano. O trap abaixo garante um "docker stop" explícito sempre
# que este shell terminar (janela fechada, Ctrl+C, ou o comando acabar),
# para que o "docker wait" mais abaixo realmente destrave e feche o Terminal 2.
STOP_ON_EXIT="trap 'docker stop $CONTAINER_NAME >/dev/null 2>&1' EXIT; trap 'docker stop $CONTAINER_NAME >/dev/null 2>&1; exit 1' HUP INT TERM"

echo "🤖 Preparando ambiente com dockers (modo produção)..."
# Sem "exec bash" ao final: quando o container for encerrado ("exit" dado
# dentro dele, ou "docker stop" externo), o "docker run" retorna e esta
# janela (Terminal 1) se fecha sozinha.
gnome-terminal -- bash -ic "$STOP_ON_EXIT; $RUN_CMD"

echo "⏳ Aguardando o contêiner '$CONTAINER_NAME' iniciar..."
until docker ps --format '{{.Names}}' | grep -qw "$CONTAINER_NAME"; do
    sleep 1
done

echo "⏳ Aguardando o nó subir (sem compilação nesta imagem) antes de abrir o visualizador..."
sleep 5

# Sem "exec bash" ao final: quando o contêiner do Terminal 1 for encerrado,
# este processo também morre e a janela se fecha sozinha.
gnome-terminal -- bash -ic "$EXEC_CMD"

echo "✅ Ambos os terminais foram lançados."
echo "🔗 Aguardando o contêiner '$CONTAINER_NAME' para encerrar o segundo terminal quando o primeiro for fechado..."
docker wait "$CONTAINER_NAME" >/dev/null 2>&1

echo "🛑 Contêiner '$CONTAINER_NAME' encerrado. Finalizando o visualizador (Terminal 2), se ainda estiver aberto..."
pkill -f "docker exec -it $CONTAINER_NAME" 2>/dev/null

echo "✅ Ambiente encerrado com segurança."
