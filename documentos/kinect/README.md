# ros2_nite2_tracker

Projeto ROS 2 (Humble) para captura e rastreamento de esqueleto com sensores
Kinect, utilizando **OpenNI2** e **NiTE2** (com driver `libfreenect` para
Kinect v1), publicando imagens e transformações (`tf2`) para uso com
ferramentas como `rviz2` e `rqt_image_view`. Todo o ambiente é empacotado em
um contêiner Docker para evitar a instalação manual das dependências no
host.

Este guia técnico complementa o README principal, que concentra a arquitetura,
os perfis Docker e o fluxo de inicialização conjunto. Execute os comandos no host
a partir da raiz do repositório. Para iniciar Kinect, UR3 e infraestrutura
juntos, consulte [`../../README.md`](../../README.md#kinect-e-ur3-juntos).
Os scripts independentes descritos abaixo continuam disponíveis.

## Resumo: integração Kinect + UR3 sem ArUco (estado em 2026-11-14)

**Resultado:** com o Kinect montado atrás do UR3 e uma calibração manual (medida
com trena, sem ArUco), o UR3 real foi levado, a 27 % de velocidade, de `home` até
um ponto final fixo à frente da mesa (≈ 79 s). Isso valida a cadeia
*calibração → transformação → cinemática inversa → trajetória → robô*. **Não**
valida a calibração absoluta em todo o espaço de trabalho nem a captura da mão
durante a execução (ver [Limitações](#limitações-e-pendências)).

### Como as peças se encaixam

```
Kinect ──► nite2_tracker (contêiner ros2-kinect)  ──► tf: k1 → k1_right_hand_<id>
              + tf estática manual base_link → k1  (static_camera_to_robot_tf.launch.py)
                                   │  (mesmo grafo ROS 2, rede host + docker/fastdds_udp.xml)
UR3 ──► driver ROS 2 (host) ──► /joint_states, tf base_link → … → tool0, /robot_description
                                   │
scripts/robots/ur3/real/execute_hand_trajectory.py (raiz do repositório integrado)
   alvo → IK → trajetória → verificação (mesa + plano traseiro) → rosbridge → UR3
```

### Eixos e frames (leia antes de ajustar qualquer valor)

| Frame | +X | +Y | +Z |
|---|---|---|---|
| `base_link` (calibração) | **direita** (de quem olha para a frente do robô; o Kinect fica deste lado) | **frente do robô** | cima (Z=0 = tampo da mesa) |
| `base` (driver; usado pelo planejador) | −X de `base_link` | −Y de `base_link` (frente = Y negativo) | cima |
| `k1` (Kinect, já com X invertido) | **esquerda** do sensor | cima | **profundidade** (para onde a lente olha) |

`base` e `base_link` diferem por uma rotação de 180° em Z. A calibração é
em `base_link`; o planejamento do UR3 usa `base`. Os parâmetros de calibração são
eixos do **robô** (`base_link`), não do Kinect: o eixo x do próprio Kinect aponta
para a esquerda dele, ou seja, para −X de `base_link`.

### Parâmetros de calibração (`base_link → k1`)

Edite os `default_value` em
[`static_camera_to_robot_tf.launch.py`](../../ros2_ws/src/ros2_kinect_openni/launch/static_camera_to_robot_tf.launch.py),
cujos comentários explicam cada valor. Para aplicar alterações, reinicie a
sessão dev; em produção, reconstrua a imagem antes de reiniciar, conforme
[a seção de calibração](#passo-2--gravar-os-valores-medidos-no-projeto).

| Parâmetro | Valor | O que ajusta |
|---|---|---|
| `x` | 0,389 m | **Lateral**: positivo = Kinect à **direita** do robô (negativo = esquerda); o robô fica à esquerda do Kinect. Aumentar desloca os pontos detectados para a direita (+X). |
| `y` | −0,394 m | **Frente/trás**: negativo = Kinect atrás da base; o robô fica 39,4 cm à frente da lente. Aumentar desloca os pontos para a frente do robô. |
| `z` | 0,44 m | **Altura** da lente acima do tampo (Z=0). Aumentar sobe os pontos. |
| `roll` | 1,5708 | **Inclinação para cima/baixo**. Aumentar inclina o Kinect para baixo. |
| `pitch` | 0 | **Inclinação lateral** (horizonte torto). |
| `yaw` | 3,1416 | **Giro horizontal**. Aumentar gira o olhar para −X (esquerda do Kinect). |

`roll = 1,5708` e `yaw = 3,1416` não são inclinações: só mapeiam os eixos do
Kinect (esquerda/cima/profundidade) para `base_link`. Ajuste somando pequenos
desvios (0,01 rad ≈ 0,6° ≈ 1 cm a 1 m). Para conferir, use
`shell/validate_calibration_walk.py` e compare pontos físicos conhecidos com
`ros2 run tf2_ros tf2_echo base_link k1_right_hand_1`.

### Iniciar tudo junto

Siga o fluxo integrado do [README principal](../../README.md#kinect-e-ur3-juntos).
Ele inicia Kinect, TF manual, driver UR3 e serviços MCP/rosbridge; não envia
movimentos. Para os limites e opções do planejamento, consulte também
[`scripts/robots/README.md`](../../scripts/robots/README.md).

### Mover o UR3 até a mão direita (leitura pelo Kinect)

Com o Kinect e o UR3 iniciados, na raiz deste repositório:

1. **Confira que a mão é rastreada** (opcional): num terminal com ROS 2,
   `ros2 run tf2_ros tf2_echo base_link k1_right_hand_1` deve mostrar uma posição que muda
   quando você mexe a mão direita (troque `1` pelo ID ativo, ver "Now tracking user N" no
   terminal do Kinect; o rótulo left/right do NiTE é invertido no código).
2. **Simule primeiro** (não envia nada ao robô):

   ```bash
   source /opt/ros/humble/setup.bash
   python3 scripts/robots/ur3/real/execute_hand_trajectory.py --capture-hand --countdown 10
   ```

   Durante a contagem (`--countdown`, padrão 5 s), fique diante do Kinect com a mão
   direita estendida **no ponto exato aonde a ferramenta deve ir** e parada: à frente do
   robô, acima do tampo e fora do próprio braço. Após a contagem, o script usa o menor ID de
   usuário que tenha mão direita recente (< 1 s); um mesmo corpo pode aparecer com mais de
   um ID e isso não é tratado. Ele imprime a mão em `base`, a IK, a duração (a trajetória é
   esticada pela escala de velocidade do pendant) e a verificação de mesa e plano traseiro.
   Se a IK falhar ou o resultado for `REPROVADO`, nada é enviado: mude a mão de posição e
   repita.
3. **Execute**: repita o comando com `--execute`. Depois da captura e da aprovação, o script
   pede que você digite `EXECUTAR`. **Tire a mão do alvo e saia do alcance do robô, vá ao
   computador, mantenha a outra mão no botão de parada e só então digite.** O alvo fica
   **congelado** no instante da captura: o robô não acompanha a mão depois disso. Sem
   `--standoff`, a ferramenta vai até a posição exata detectada; use `--standoff 0.15`
   para parar 15 cm antes.

O ponto detectado é o da articulação da mão rastreada pelo NiTE, que tem erro de alguns
centímetros e depende da calibração (aproximada). O caminho `--capture-hand --execute`
**ainda não foi executado no robô real**: foram testados no robô o ponto fixo e, em
simulação, o planejamento a partir de uma mão real capturada.

### Segurança modelada

Antes de qualquer envio o script recusa trajetórias que violem **(1)** o tampo da
mesa (Z ≥ 0 até 3 cm à frente da borda da base, folga 2 cm) e **(2)** um plano
vertical traseiro em `Y = −6,4 cm` de `base_link` (computador, pendant e costas do
robô ficam atrás; folga 5 mm), usando as malhas de colisão do UR3 e uma caixa da RG2
(213 × 149 × 36 mm).

### Limitações e pendências

- A calibração é **aproximada**: translação e orientação não foram validadas em todo o
  espaço; os testes de trena cobriram deslocamentos relativos (≈ 10 % de erro no eixo
  frontal) e a altura (≈ 3,6 cm).
- Só o ponto fixo foi executado no robô real. A captura da mão (`--capture-hand`) só foi
  usada em simulação (planejamento a partir de uma mão real), nunca executada; o NiTE pode oscilar IDs de usuário e uma vez encerrou com
  `exit code -11` (não investigado).
- Não há modelo de cabos, adaptadores, computador/pendant nem do movimento entre as
  amostras de 20 Hz. Mesa e plano são estimativas manuais.
- A velocidade é definida no pendant (27 % no teste). O modo de segurança estava `REDUCED`.
- `--transport action` exige `ros-humble-control-msgs` no rosbridge (já no
  `docker/Dockerfile.rosbridge`; requer reconstruir a imagem). O padrão `topic` não recebe resultado
  do controlador e para o robô enviando uma trajetória de manter posição.

## Pacotes

- **`ros2_kinect_openni`**: nó `nite2_tracker`, responsável por inicializar o
  dispositivo Kinect via OpenNI2, rastrear usuários com NiTE2, publicar
  imagens de profundidade/cor (`sensor_msgs/msg/Image`) e transmitir as
  poses das articulações via `tf2_ros::TransformBroadcaster`. Inclui um
  arquivo de launch ([`double_kinect.yaml`](../../ros2_ws/src/ros2_kinect_openni/launch/double_kinect.yaml))
  para rodar múltiplas instâncias do nó (ex.: dois Kinects) com parâmetros
  distintos (`camera_frame`, `output_image`, `device_uri`).

  Parâmetros do nó `nite2_tracker`:
  - `camera_frame` (string, padrão `k1`): `frame_id` usado nas transformações e imagens.
  - `output_image` (string, padrão `k1_image`): tópico da imagem colorida anotada com o esqueleto. O tópico `<output_image>/camera_info` também é publicado.
  - `output_depth_image` (string, padrão `k1_depth_image`): tópico da imagem de profundidade bruta (`16UC1`, em milímetros). O tópico `<output_depth_image>/camera_info` também é publicado.
  - `device_uri` (string, padrão vazio = `ANY_DEVICE`): URI OpenNI2 do sensor a abrir. Só é necessário definir ao usar mais de um Kinect simultaneamente (veja o exemplo em `double_kinect.yaml`); descubra o valor com `NiViewer` (incluso no OpenNI2) ou `lsusb`/`udevadm`.

  A `CameraInfo` publicada é uma aproximação calculada a partir do campo de
  visão nominal do sensor (o OpenNI2 não expõe calibração intrínseca real);
  substitua por uma calibração própria se precisão métrica for necessária.
- **`openni_tracker_test`**: nó `SkeletonTracking` de teste/prototipagem para
  rastreamento de esqueleto com OpenNI2/NiTE2.
- **`aruco`, `aruco_msgs`, `aruco_ros`** ([`src/aruco_ros`](../../ros2_ws/src/aruco_ros)): detecção e
  estimação de pose de marcadores ArUco a partir de imagem/`CameraInfo`
  (`cv_bridge`/OpenCV), publicando `aruco_msgs/msg/Marker(Array)`,
  transformações `tf2` e imagem anotada. Inclui os nós `single` (um
  marcador), `double` (dois marcadores) e `marker_publisher` (múltiplos
  marcadores), com launch files em
  [`src/aruco_ros/aruco_ros/launch`](../../ros2_ws/src/aruco_ros/aruco_ros/launch).
- **`easy_handeye2`, `easy_handeye2_msgs`** ([`src/easy_handeye2`](../../ros2_ws/src/easy_handeye2)):
  calibração *hand-eye* (câmera-garra/base) independente de hardware
  específico de robô, com amostragem de transformações via `tf2`, cálculo
  da calibração (backend OpenCV) e widgets `rqt` (`rqt_calibrator`,
  `rqt_evaluator`) para calibrar e avaliar o resultado interativamente.

## Requisitos

- Docker
- Um sensor Kinect (v1, via `libfreenect`) conectado por USB
- Linux com servidor gráfico X11 (para visualizar imagens/`rviz2`)

## Sobre a escolha de bibliotecas (Kinect v1)

Para quem tem apenas um **Kinect v1** disponível, `libfreenect` (driver) +
`OpenNI2` (acesso a cor/profundidade) + `NiTE2` (esqueleto 3D) continuam
sendo o caminho mais direto: NiTE2, apesar de antigo e fechado, entrega
rastreamento de esqueleto a partir da profundidade sem exigir GPU nem
treinamento/integração de um modelo próprio. Não há um substituto igualmente
simples e maduro para esse hardware específico. Alternativas como MediaPipe
Pose ou MMPose/RTMPose são mais modernas, mas exigem integrar a estimativa
de pose 2D com a profundidade do sensor por conta própria, sem garantia de
esqueleto 3D tão direto quanto o do NiTE2.

## Início rápido

### 1. Construir a imagem Docker

O [`Dockerfile`](../../docker/Dockerfile.kinect) tem 3 estágios: `builder` (compila OpenNI2,
`libfreenect` e baixa o NiTE2), `runtime` (imagem de produção, enxuta, só
roda os nós já compilados, sem toolchain de build) e `dev` (estende o
`runtime` com compilador/headers/`rviz2`, para o fluxo abaixo de
desenvolvimento com `ros2_ws/src/` montado).

Build de desenvolvimento (`dev`, é o que o
[`shell/start_kinect.sh`](../../shell/start_kinect.sh) espera):

```bash
docker compose --profile kinect-dev build kinect-dev
```

Build de produção (`runtime`, sem toolchain de build, imagem menor):

```bash
docker compose --profile kinect-prod build kinect-prod
```

### 2. Liberar acesso gráfico ao Docker

```bash
xhost +local:root
```

### 3. Iniciar o contêiner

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

### 4. Compilar e executar dentro do contêiner

```bash
cd /ros2_ws
source /opt/ros/humble/setup.bash

colcon build --symlink-install
source /ros2_ws/install/setup.bash

ros2 run ros2_kinect_openni nite2_tracker
```

## Script de orquestração

O script [`shell/start_kinect.sh`](../../shell/start_kinect.sh) automatiza o
fluxo acima: sobe o contêiner principal, compila os pacotes, executa o nó
`nite2_tracker` e publica a transformação manual `base_link → k1`, além de
abrir um segundo terminal (no mesmo contêiner) com o
`rqt_image_view` já apontando para o tópico de imagem publicado. Ele espera
a imagem `ros2-kinect-humble:latest` (estágio `dev`) já construída.
**Atenção:** se já existir um contêiner chamado `ros2-kinect`, o script o
remove mesmo se estiver em execução. O script de produção faz o mesmo com
`ros2-kinect-prod`. Eles são independentes do inicializador integrado.

Dê permissão de execução ao script (necessário apenas na primeira vez) e
execute-o:

```bash
chmod +x shell/start_kinect.sh
./shell/start_kinect.sh
```

[`shell/start_kinect_prod.sh`](../../shell/start_kinect_prod.sh) é a variante
para a imagem `ros2-kinect-humble:prod` (estágio `runtime`): sem `ros2_ws/src/`
montado e sem `colcon build`, só roda o nó já compilado; ela **não publica**
a transformação manual automaticamente. Nenhum dos dois
scripts builda a imagem sozinho — rode o build Compose correspondente
(seção acima) antes, sempre que a tag não existir mais localmente
(`docker images` mostra as tags disponíveis).

```bash
chmod +x shell/start_kinect_prod.sh
./shell/start_kinect_prod.sh
```

## Documentação adicional

Comandos Docker/ROS 2 detalhados para uso no dia a dia (build, execução,
solução de problemas de X11, compilação seletiva de pacotes, etc.) estão em
[`Comandos Docker.md`](Comandos%20Docker.md).

Tutoriais complementares em PDF/ODT sobre o uso do Kinect/NiTE2 e a criação
de pacotes ROS estão disponíveis neste diretório:

- `Tutorial Kinect e Nite2.pdf`
- `Tutorial Pacote Ros.pdf`

## Estrutura do repositório

```
docker/
  Dockerfile.kinect          # Build multi-estágio: builder -> runtime -> dev
  kinect-entrypoint.sh       # Sourcea ROS 2 + workspace antes do comando
shell/
  start_kinect.sh           # Orquestra contêiner (dev) + nó de rastreamento + visualizador
  start_kinect_prod.sh      # Mesma orquestração, para a imagem de produção (runtime)
ros2_ws/src/
  ros2_kinect_openni/        # Nó principal (nite2_tracker) + launch/static_camera_to_robot_tf.launch.py (tf manual câmera↔robô)
  openni_tracker_test/       # Nó de teste de rastreamento de esqueleto
  aruco_ros/                 # Detecção/pose de marcadores ArUco (aruco, aruco_msgs, aruco_ros)
  easy_handeye2/             # Calibração hand-eye (easy_handeye2, easy_handeye2_msgs)
```

## Revisão: correções de robustez em `nite2_tracker` (2026-09)

Contexto: com apenas um Kinect v1 disponível, avaliou-se se a stack
`libfreenect + OpenNI2 + NiTE2` ainda era a mais adequada. Conclusão: sim,
é o caminho mais direto para obter esqueleto 3D sem GPU/modelo próprio (veja
["Sobre a escolha de bibliotecas"](#sobre-a-escolha-de-bibliotecas-kinect-v1)
acima). A stack foi mantida e as seguintes correções foram aplicadas ao nó:

- **Seleção de dispositivo**: novo parâmetro `device_uri` (antes o nó sempre
  abria `ANY_DEVICE`, o que causaria colisão ao rodar dois Kinects).
- **Inicialização de streams**: removida a duplicação de `start()` em
  cor/profundidade e corrigida a ordem (`setVideoMode()` antes de `start()`).
- **Falhas de inicialização**: erros do OpenNI, do dispositivo, dos streams,
  do NiTE2 e do `UserTracker` agora lançam exceção (antes o nó seguia
  "meio construído" e rodava em estado inválido); `main()` captura e encerra
  com log claro em vez de deixar o processo em estado indefinido.
- **Limite de usuários**: IDs de usuário são validados contra `kMaxUsers`
  antes de indexar os arrays de estado (antes havia risco de estouro de
  buffer); os arrays deixaram de ser globais e passaram a ser membros da
  classe.
- **Novos tópicos**: publisher de profundidade bruta (`output_depth_image`,
  `16UC1`) e de `CameraInfo` para cor e profundidade (`<tópico>/camera_info`),
  com `stamp`/`frame_id` corretos (a imagem de cor antes saía sem header
  preenchido).
- **Launch**: [`double_kinect.yaml`](../../ros2_ws/src/ros2_kinect_openni/launch/double_kinect.yaml)
  ganhou um exemplo de `device_uri` para evitar que dois nós abram o mesmo
  sensor.

Validação anterior à reorganização: build completo da imagem dev (inclui o
`colcon build` dos pacotes) rodado com sucesso, confirmando que o código
compila sem erros. Teste funcional com o Kinect físico conectado ainda
precisa ser feito em laboratório.

## Adição de `aruco_ros` e `easy_handeye2` (2026-09)

Os pacotes [`src/aruco_ros`](../../ros2_ws/src/aruco_ros) e
[`src/easy_handeye2`](../../ros2_ws/src/easy_handeye2) foram incorporados ao workspace, e o
`Dockerfile` foi ajustado para compilá-los e disponibilizá-los em runtime:

- `colcon build` no estágio `builder` deixou de usar `--packages-select`,
  passando a compilar todo o conteúdo de `src/`.
- `python3-pip` foi adicionado (builder e runtime) para resolver a
  dependência `python-transforms3d-pip` do `easy_handeye2` via `rosdep`/`pip`.
- O estágio `runtime` passou a rodar `rosdep install --dependency-types=exec`
  sobre `src/` antes de copiar os artefatos do `builder`, garantindo que
  dependências de execução (ex.: `rqt_gui`, `rqt_gui_py`, `transforms3d`)
  também sejam instaladas na imagem de produção.

Validação anterior à reorganização: builds `builder` e `runtime`
completos rodados com sucesso — os 7 pacotes do workspace (`aruco`,
`aruco_msgs`, `aruco_ros`, `easy_handeye2`, `easy_handeye2_msgs`,
`openni_tracker_test`, `ros2_kinect_openni`) compilam sem erros, e
`ros2 pkg list`/`ros2 pkg executables` confirmam que todos os nós ficam
registrados na imagem `runtime`.

## Integração com o UR3 sem ArUco: calibração manual da câmera + mão detectada

Fluxo para quem já sabe, por medição física, a pose do Kinect em relação à
base do UR3 e não quer depender de marcador ArUco/`easy_handeye2` para
calibrar. A posição 3D da mão detectada fica disponível via `tf2` no
referencial do robô. O rastreador não move o robô por si só; o movimento é feito
pelos scripts de controle deste repositório (ver o resumo acima).
Os valores iniciais são estimativas, não uma calibração validada: não os use
para movimentar o robô perto de pessoas.

**Pré-requisito:** workspace `ros-mcp-UR3-antigravity` (driver do UR3 +
`ros-mcp-server`/`rosbridge`) configurado — os componentes publicam
no mesmo grafo ROS 2 quando rodam com rede de host, sem precisar de nenhum
código de integração extra.

### Passo 1 — Medir a pose da câmera em relação à base do UR3 (uma vez só)

Com o Kinect e o UR3 montados na posição final de trabalho, meça:

- **Translação** `x`, `y`, `z` (metros): da origem do `base_link` do UR3
  até o ponto focal (lente) do Kinect, nos eixos do robô (confirme a
  orientação desses eixos adicionando um display `TF` no `rviz2` antes de
  medir). São os deslocamentos da base **até a câmera**, não o contrário.
- **Rotação** `roll`, `pitch`, `yaw` (radianos): quanto o eixo óptico da
  referencial `k1` está girado em relação aos eixos do `base_link`.
  Nesta montagem, a hipótese é `k1` com X para a esquerda do sensor, Y para
  cima e Z para a frente do sensor, apontando aproximadamente para +Y do
  robô. Isso corresponde a `roll = π/2`, `pitch = 0`, `yaw = π`, se
  estiver nivelado e alinhado. Meça inclinação e desalinhamentos reais.

### Passo 2 — Gravar os valores medidos no projeto

Edite os `default_value` dos argumentos do launch file
[`static_camera_to_robot_tf.launch.py`](../../ros2_ws/src/ros2_kinect_openni/launch/static_camera_to_robot_tf.launch.py)
com os valores medidos (o cabeçalho do arquivo explica o que cada valor ajusta,
os eixos e os sentidos). Valores iniciais para esta montagem:

```python
DeclareLaunchArgument('x', default_value='0.389', ...),
DeclareLaunchArgument('y', default_value='-0.394', ...),
DeclareLaunchArgument('z', default_value='0.44', ...),
DeclareLaunchArgument('roll', default_value='1.5708', ...),
DeclareLaunchArgument('pitch', default_value='0.0', ...),
DeclareLaunchArgument('yaw', default_value='3.1416', ...),
```

Os componentes horizontais são aproximações baseadas em medições da borda
da base até a projeção da lente: 32,5 cm em +X e 33 cm em −Y, somando-se
6,4 cm do raio nominal da base. A altura de 44 cm foi informada para a
montagem. Projeção da lente, alinhamento e ângulos ainda precisam ser
conferidos; os valores não equivalem a uma calibração validada. Um erro de
inclinação de 5° pode causar cerca de 17 cm de erro lateral ou vertical a 2 m.

Edite o arquivo em `ros2_ws/src/` no host. No modo dev, reinicie a sessão para
recompilar o workspace e aplicar os valores. No modo integrado de produção,
reconstrua a imagem com `docker compose --profile kinect-prod build kinect-prod`
e então reinicie a sessão; reiniciar sem reconstruir mantém a calibração antiga.
O script independente de produção não publica essa TF. Um publicador estático em
execução não recarrega alterações automaticamente.

### Terminal 1 — Kinect + `nite2_tracker`

```bash
./shell/start_kinect.sh
```

O `start_kinect.sh` inicia o rastreador **e** a transformação estática
automaticamente. Não inicie outro publicador para o mesmo par de frames.
Ele sobe o container com o perfil Fast DDS só-UDP
[`docker/fastdds_udp.xml`](../../docker/fastdds_udp.xml). Sem ele, o container e
processos ROS 2 do host (como o driver do UR3) descobrem uns aos outros, mas
não trocam mensagens `tf` — a árvore fica dividida e `base_link`↔`k1` nunca
se junta.

### Validação da calibração

Com o container, o driver do UR3 e a `tf` estática rodando, confira primeiro
os sentidos por deslocamentos medidos com trena, mantendo distância segura
do robô parado:

```bash
source /opt/ros/humble/setup.bash
python3 shell/validate_calibration_walk.py --step 1.0 --countdown 30
```

Ela pede para você parar em P0, depois a 1 m em linha reta em direção à
lente do Kinect (P1) e a 1 m para o lado do robô, perpendicular (P2), tudo
medido com trena, e compara o deslocamento medido em `base_link` com o
esperado (`P1−P0 = (0, −1, 0)`, `P2−P0 = (−1, 0, 0)`) para a hipótese de
alinhamento acima. Esse teste verifica orientação e escala relativas, mas
**não valida a translação absoluta**: ela cancela nos deslocamentos.
Para validá-la, compare pontos físicos conhecidos e independentes em
`base_link`, em diferentes posições, sem aproximar uma pessoa de um robô
energizado. O script `validate_calibration.py` supõe um offset de TCP e
propõe colocar a mão junto à garra; não execute esse procedimento junto a um
robô energizado, nem aceite o offset sem medi-lo.

Para inspecionar a transformação fixa, no host:

```bash
source /opt/ros/humble/setup.bash
ros2 run tf2_ros tf2_echo base_link k1
```

Ela só mostra a montagem configurada; não muda com a pessoa nem comprova
que a calibração está correta.

### Terminal 2 — UR3 + `ros-mcp-server`/`rosbridge`

```bash
./shell/start_robot.sh
```

Confirme que o driver publica `tf` de `base_link` até o efetuador
(`tool0`):

```bash
ros2 run tf2_ros tf2_echo base_link tool0
```

### Terminal 3 — ler a posição da mão detectada

O `nite2_tracker` já publica, via `tf2`, uma transformação por articulação
de cada pessoa rastreada (incluindo as mãos), no padrão de frame
`<camera_frame>_<articulação>_<id_da_pessoa>` (ex.: `k1_right_hand_1`).
Descubra o `id_da_pessoa` ativo pelo log do Terminal 1 (mensagem `"Now
tracking user N"`).

Com a transformação automática (câmera↔robô) e a do `nite2_tracker`
(câmera↔mão) ambas de pé, o `tf2` já compõe as duas automaticamente — a
pose da mão sai direto no referencial do robô:

```bash
docker exec -it ros2-kinect bash -c \
  "source /opt/ros/humble/setup.bash && source /ros2_ws/install/setup.bash && \
   ros2 run tf2_ros tf2_echo base_link k1_right_hand_1"
```

Ao contrário da transformação fixa, esses valores **mudam em tempo real** conforme
a pessoa move a mão.

Para o objetivo de aproximar o UR3 da mão, a posição (translação, em
metros) já é suficiente — a orientação publicada por articulação costuma
vir como quaternion identidade (o NiTE2 não estima orientação confiável
para a maioria das juntas, mãos incluídas) e pode ser ignorada. No código
de controle do UR3, use
`tf2_ros::Buffer::lookupTransform("base_link", "k1_right_hand_1", ...)`
(ou `tf2_ros.Buffer.lookup_transform` em `rclpy`) e use só
`transform.translation.x/y/z` como ponto-alvo; defina a orientação do
efetuador por conta própria (ex.: fixa, ou calculada a partir do vetor
`elbow → hand`).

**Nota sobre o lado (esquerda/direita):**
[`nite2_tracker.cpp`](../../ros2_ws/src/ros2_kinect_openni/src/nite2_tracker.cpp) inverte
intencionalmente o rótulo ao nomear os frames — `..._right_hand_...`
corresponde à mão que o NiTE2 identifica como `JOINT_LEFT_HAND`. Teste
empiricamente (mexa a mão e veja qual frame se move) antes de usar no
controle do UR3.

**Nota sobre o eixo x:** o NiTE2 entrega x/y/z = direita/cima/frente
(sistema espelhado). O `nite2_tracker` inverte o sinal de x ao publicar a
`tf`, de modo que `k1` é destro (x = esquerda do sensor, y = cima,
z = frente) e a `tf` estática de calibração (rotações puras) funciona.
Identificado ao andar de lado em frente ao Kinect (o x aumentava ao ir para
a esquerda do sensor, quando deveria diminuir).

**Precisão:** depende da montagem, medição, alinhamento e precisão do
rastreamento. Valide a posição absoluta e a orientação em vários pontos
antes de considerar qualquer uso em controle. Mesmo depois de calibrado,
este projeto não fornece limites de segurança, planejamento de movimento,
detecção de colisão ou proteção para interação humana.