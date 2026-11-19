# Comandos Docker e ROS 2

Este projeto utiliza ROS 2 Humble, Docker e os pacotes `ros2_kinect_openni` e
`openni_tracker_test` para trabalhar com sensores Kinect/OpenNI/NiTE.
Execute os comandos no host a partir da raiz do repositório.

## Construir a imagem Docker

O Dockerfile tem 3 estágios: `builder` (compila tudo), `runtime` (imagem de
produção, só roda os nós já compilados, sem toolchain de build) e `dev`
(estende o `runtime` com compilador/headers/rviz2, para o fluxo de
desenvolvimento com `ros2_ws/src/` montado — é o alvo usado pelo
`shell/start_kinect.sh`).

Build de desenvolvimento (`dev`):

```bash
docker compose --profile kinect-dev build kinect-dev
```

Build de produção (`runtime`, sem toolchain de build, imagem menor):

```bash
docker compose --profile kinect-prod build kinect-prod
```

## Permitir acesso gráfico ao Docker

Necessário para utilizar aplicações gráficas, como `rviz2`:

```bash
xhost +local:root
```

### Solução de problemas: erro de autorização X11

Se aparecer `Authorization required, but no authorization protocol specified`
ou `could not connect to display`, verifique, no **host** (fora do
contêiner):

- O comando `xhost +local:root` foi executado **depois** de abrir a sessão
  gráfica atual (ele precisa ser refeito a cada login/reinício da sessão X).
- O valor de `echo $DISPLAY` no host é o mesmo visto dentro do contêiner.

Se o problema persistir, tente uma permissão mais específica ou mais
permissiva (temporariamente, apenas para depuração):

```bash
xhost +SI:localuser:root
# ou, como último recurso:
xhost +
```

## Iniciar o contêiner

Execute na raiz do projeto:

```bash
docker run -it --rm \
  --name ros2-kinect \
  --privileged \
  --network host \
  -e DISPLAY="$DISPLAY" \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v /dev/bus/usb:/dev/bus/usb \
  -v "$(pwd)/ros2_ws/src:/ros2_ws/src" \
  ros2-kinect-humble:latest
```

### Principais opções utilizadas

- `--name ros2-kinect`: fixa o nome do contêiner, para não precisar consultar o ID a cada vez.
- `--privileged`: permite acesso ao hardware USB.
- `--network host`: compartilha a rede do computador com o contêiner.
- `-e DISPLAY="$DISPLAY"`: permite o uso de aplicações gráficas.
- `/tmp/.X11-unix`: compartilha o servidor gráfico X11.
- `/dev/bus/usb`: disponibiliza os dispositivos USB ao contêiner.
- `ros2_ws/src:/ros2_ws/src`: sincroniza o código-fonte com o computador host.
- `--rm`: remove o contêiner ao sair.

## Abrir um novo terminal no mesmo contêiner

Para rodar outro comando (ex.: `rqt_image_view`, `rviz2`) enquanto um nó já
está em execução, não crie um novo contêiner com `docker run` — isso não
teria acesso ao mesmo processo ROS nem ao dispositivo USB já em uso. Em vez
disso, abra um novo terminal no host e entre no contêiner existente, usando
o nome fixo definido em `--name`:

```bash
docker exec -it ros2-kinect bash
```

Cada shell novo precisa sourcear o ambiente ROS 2 novamente:

```bash
source /opt/ros/humble/setup.bash
source /ros2_ws/install/setup.bash
```

## Preparar o ambiente ROS 2

Dentro do contêiner:

```bash
cd /ros2_ws
source /opt/ros/humble/setup.bash
```

## Compilar os pacotes

```bash
cd /ros2_ws

colcon build \
  --symlink-install \
  --packages-select openni_tracker_test ros2_kinect_openni

source /ros2_ws/install/setup.bash
```

Para compilar somente um pacote:

```bash
colcon build \
  --symlink-install \
  --packages-select ros2_kinect_openni
```

```bash
colcon build \
  --symlink-install \
  --packages-select openni_tracker_test
```

Para remover arquivos de compilações anteriores:

```bash
rm -rf build install log
```

## Verificar os pacotes

Listar os pacotes relacionados ao projeto:

```bash
ros2 pkg list | grep -E 'openni|tracker|kinect'
```

Listar os executáveis disponíveis:

```bash
ros2 pkg executables ros2_kinect_openni
ros2 pkg executables openni_tracker_test
```

Ver a localização de um pacote:

```bash
ros2 pkg prefix ros2_kinect_openni
ros2 pkg prefix openni_tracker_test
```

## Executar os pacotes

Depois de consultar os executáveis disponíveis, execute o programa desejado:

```bash
ros2 run ros2_kinect_openni NOME_DO_EXECUTAVEL
```

ou:

```bash
ros2 run openni_tracker_test NOME_DO_EXECUTAVEL
```

Substitua `NOME_DO_EXECUTAVEL` pelo nome exibido por
`ros2 pkg executables`.

## Localizar e executar arquivos de launch

Localizar arquivos de launch:

```bash
find /ros2_ws/src -type f \
  \( -name "*.launch.py" -o -name "*.launch.xml" -o -name "*.launch" \)
```

Executar um arquivo de launch:

```bash
ros2 launch NOME_DO_PACOTE NOME_DO_ARQUIVO.launch.py
```

Exemplo:

```bash
ros2 launch ros2_kinect_openni NOME_DO_ARQUIVO.launch.py
```

## Verificar o sensor USB

Listar dispositivos USB:

```bash
lsusb
```

Verificar dispositivos de vídeo:

```bash
ls -l /dev/video*
```

Verificar os nós ROS 2 em execução:

```bash
ros2 node list
```

Verificar os tópicos publicados:

```bash
ros2 topic list
```

## Inspecionar tópicos

Filtrar tópicos relacionados à câmera, profundidade ou rastreamento:

```bash
ros2 topic list | grep -E \
  'camera|image|depth|point|skeleton|body|joint|openni|kinect'
```

Ver informações de um tópico:

```bash
ros2 topic info /NOME_DO_TOPICO
```

Ver o tipo das mensagens:

```bash
ros2 topic type /NOME_DO_TOPICO
```

Exibir as mensagens publicadas:

```bash
ros2 topic echo /NOME_DO_TOPICO
```

Ver a frequência de publicação:

```bash
ros2 topic hz /NOME_DO_TOPICO
```

Ver a largura, altura e outras características de uma imagem:

```bash
ros2 topic echo /NOME_DO_TOPICO --once
```

## Inspecionar nós e parâmetros

Ver informações sobre um nó:

```bash
ros2 node info /NOME_DO_NO
```

Listar os parâmetros de um nó:

```bash
ros2 param list /NOME_DO_NO
```

Consultar um parâmetro:

```bash
ros2 param get /NOME_DO_NO NOME_DO_PARAMETRO
```

Alterar um parâmetro em execução:

```bash
ros2 param set /NOME_DO_NO NOME_DO_PARAMETRO VALOR
```

## Visualização

Iniciar o RViz:

```bash
rviz2
```

Se o pacote `image_tools` estiver instalado, visualizar uma imagem:

```bash
ros2 run image_tools showimage \
  --ros-args \
  -r image:=/NOME_DO_TOPICO_DE_IMAGEM
```

Ver a árvore de transformações:

```bash
ros2 run tf2_tools view_frames
```

## Fluxo completo de uso

No computador host, execute na raiz do projeto:

```bash
docker compose --profile kinect-dev build kinect-dev

xhost +local:root

docker run -it --rm \
  --name ros2-kinect \
  --privileged \
  --network host \
  -e DISPLAY="$DISPLAY" \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v /dev/bus/usb:/dev/bus/usb \
  -v "$(pwd)/ros2_ws/src:/ros2_ws/src" \
  ros2-kinect-humble:latest
```

Dentro do contêiner:

```bash
cd /ros2_ws

source /opt/ros/humble/setup.bash

colcon build \
  --symlink-install \
  --packages-select openni_tracker_test ros2_kinect_openni

source /ros2_ws/install/setup.bash

ros2 pkg executables ros2_kinect_openni
ros2 pkg executables openni_tracker_test

ros2 topic list
```

Depois de identificar o executável correto:

```bash
ros2 run NOME_DO_PACOTE NOME_DO_EXECUTAVEL
```

## Remover a permissão gráfica

Execute no computador host:

```bash
xhost -local:root
```

## Fluxo rápido: visualizar a câmera do Kinect

Requer **dois terminais no host**, um por nó. Em cada um, é preciso liberar
o acesso gráfico (`xhost +local:root`) antes de entrar no contêiner —
mesmo que o outro terminal já tenha feito isso.

**Terminal 1 — inicia o nó de rastreamento (publica TF e a imagem anotada):**

```bash
xhost +local:root
docker run -it --rm \
  --name ros2-kinect \
  --privileged \
  --network host \
  -e DISPLAY="$DISPLAY" \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v /dev/bus/usb:/dev/bus/usb \
  -v "$(pwd)/ros2_ws/src:/ros2_ws/src" \
  ros2-kinect-humble:latest
```

Dentro do contêiner:

```bash
source /opt/ros/humble/setup.bash
source /ros2_ws/install/setup.bash
ros2 run ros2_kinect_openni nite2_tracker
```

**Terminal 2 — visualiza a imagem publicada:**

```bash
xhost +local:root
docker exec -it ros2-kinect bash
```

Dentro do contêiner:

```bash
source /opt/ros/humble/setup.bash
source /ros2_ws/install/setup.bash
ros2 run rqt_image_view rqt_image_view /k1_image
```