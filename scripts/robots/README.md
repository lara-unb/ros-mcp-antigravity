# Scripts dos robôs

Organize os scripts por robô e ambiente de execução:

```text
scripts/robots/
└── <robô>/
    ├── real/
    ├── ursim/
    ├── coppeliasim/
    └── shared/
```

Use `real/`, `ursim/` e `coppeliasim/` para códigos específicos de cada
ambiente. Coloque em `shared/` somente funções que possam ser usadas com
segurança pelos ambientes correspondentes.

Os scripts operacionais do projeto, como inicialização do Docker e entrada do
container, ficam na pasta raiz `shell/`.

## Planejamento apenas para observação: mão direita

`ur3/real/plan_hand_readonly.py` lê `/joint_states` e as transformações do
Kinect via ROS 2 no host; não conecta ao rosbridge e não publica nem envia
trajetórias. Com os dois projetos ativos, execute:

```bash
source /opt/ros/humble/setup.bash
python3 scripts/robots/ur3/real/plan_hand_readonly.py --countdown 5 --timeout 10
```

Após a contagem, o script escolhe o menor ID numérico que tiver mão direita
recente, inclusive IDs maiores que 5. IDs antigos sem dados recentes são
ignorados; o prazo limita a espera. Isso não identifica pessoas e IDs podem
ser trocados pelo NiTE. Ele imprime o alvo em `base` (não `base_link`), a
posição inicial do TCP, o resultado da cinemática inversa e o resumo de
uma trajetória hipotética. Se não houver dados recentes ou o alvo estiver
incompatível com a orientação atual do TCP, termina com erro. Uma falha da
cinemática inversa não prova que o ponto seja inalcançável em toda orientação.

Esse cálculo não valida a calibração, colisões, o TCP, os limites reais ou
a segurança para execução. A trajetória não é uma instrução ao robô.

### Visualizar o plano registrado

Com o RViz e o frame `base` disponíveis, execute:

```bash
source /opt/ros/humble/setup.bash
python3 scripts/robots/ur3/real/visualize_recorded_plan.py
```

No RViz, escolha `Fixed Frame: base_link`, adicione um display `MarkerArray`
e selecione o tópico `/ur3_plan_readonly/markers`. A linha azul mostra o
percurso do TCP; a esfera vermelha, o alvo; e as linhas laranja, 11 poses
aproximadas das origens DH. Os valores do alvo e das juntas são os valores
arredondados do teste registrado, não a posição atual do robô.

Para visualizar outro alvo, forneça aos **dois** programas os mesmos
argumentos `--hand X Y Z --joints Q1 Q2 Q3 Q4 Q5 Q6`, em metros no frame
`base` e radianos, respectivamente. Sem argumentos, ambos usam os valores
registrados anteriormente. Valores arredondados geram uma trajetória
aproximada, não necessariamente idêntica ao planejamento original.

As linhas **não mostram a geometria ou o volume varrido do braço, da garra
ou do ambiente**, e não verificam colisões. Elas não são suficientes para
autorizar movimento. O programa não envia comandos ao robô; Ctrl+C o encerra.

Para animar o modelo URDF numa árvore TF separada, mantenha o driver e RViz
ativos e execute em outro terminal:

```bash
source /opt/ros/humble/setup.bash
python3 scripts/robots/ur3/real/visualize_recorded_robot.py
```

No RViz, adicione outro `RobotModel`, configure `Description Source: Topic`,
`Description Topic: /ur3_plan_readonly/ghost_description`, `TF Prefix:
ur3_ghost` e reduza `Alpha` para distinguir o modelo simulado do robô real.
O percurso é repetido; ao fim ele volta abruptamente ao início **apenas na
visualização**. O programa obtém a descrição URDF do driver e publica juntas
e TFs isoladas. Não envia qualquer trajetória ao controlador.

A visualização mostra somente os elementos presentes no URDF recebido: se a
garra, mesa ou obstáculos não aparecem, eles não estão sendo representados.
O modelo e sua calibração também podem diferir do robô físico. Não há
detecção automática de colisão ou validação de segurança.

### Verificar tampo da mesa e plano traseiro

```bash
source /opt/ros/humble/setup.bash
python3 scripts/robots/ur3/real/check_workspace_limits.py \
  --hand X Y Z --joints Q1 Q2 Q3 Q4 Q5 Q6
```

Calcula a trajetória (sem enviar movimento) e compara as malhas de colisão do
URDF ativo e uma caixa conservadora da RG2 (213 × 149 × 36 mm, datasheet) com:

- o **tampo** (`Z = 0` em `base_link`), válido até 3 cm à frente da borda da
  base (`Y <= 0,094 m`), com folga mínima padrão de 2 cm;
- um **plano vertical traseiro** em `Y = -0,064 m` (borda traseira da base,
  raio de 6,4 cm), com folga mínima padrão de 5 mm. A base fixa é ignorada.

A pose home respeita o plano traseiro (folga mínima de 1,8 cm, no ombro).
O resultado retorna código de saída 1 se alguma regra for violada. Não inclui
cabos, adaptadores, computador/pendant (que apenas se presume estarem atrás do
plano), nem interpolação entre as amostras de 20 Hz. Posição e dimensões da
mesa são estimativas manuais.

### Executar no robô real

```bash
source /opt/ros/humble/setup.bash
# simulação (padrão): usa o ponto fixo DEFAULT_TARGET, planeja e verifica
python3 scripts/robots/ur3/real/execute_hand_trajectory.py
# outro ponto fixo (frame base) ou a mão detectada pelo Kinect
python3 scripts/robots/ur3/real/execute_hand_trajectory.py --hand X Y Z
python3 scripts/robots/ur3/real/execute_hand_trajectory.py --capture-hand
# execução: só depois de aprovado e de digitar EXECUTAR
python3 scripts/robots/ur3/real/execute_hand_trajectory.py --execute
```

O ponto final padrão é `DEFAULT_TARGET` no próprio script (fixo e estimado, em
metros, frame `base`, com os eixos comentados). Com `--capture-hand`, captura a mão direita do menor ID recente após `--countdown`
segundos (passo a passo no README do `ros2_nite2_tracker`: simule primeiro, depois
`--execute`; o alvo é congelado na captura e a mão deve sair do alcance antes de digitar
`EXECUTAR`). Esse caminho ainda não foi executado no robô real. O TCP vai até a posição do ponto (use `--standoff M` para parar antes).
Com `--execute`, o programa recusa trajetórias reprovadas pelas restrições, exige a
confirmação digitada, confere que o robô ainda está na pose do planejamento
(±0,02 rad), envia a trajetória e confere a pose final. A duração real é a da
trajetória dividida pela escala de velocidade do robô (lida de
`/speed_scaling_state_broadcaster/speed_scaling`; 21 s a 27% ≈ 79 s).

- `--transport topic` (padrão): publica em `/scaled_joint_trajectory_controller/joint_trajectory`
  e acompanha a telemetria até o alvo. Não há resultado do controlador; em Ctrl+C, erro
  ou tempo esgotado, publica uma trajetória de manter posição.
- `--transport action`: usa a action FollowJointTrajectory, com resultado
  e cancelamento por Ctrl+C. **Exige `ros-humble-control-msgs` no contêiner do
  rosbridge** (já adicionado a `docker/Dockerfile.rosbridge`; só vale após reconstruir a
  imagem e recriar o contêiner com `shell/start_robot.sh`). Sem o pacote o envio falha
  e o robô não se move.

O **botão de parada do pendant continua sendo a proteção primária**; o efeito do
cancelamento/parada por software deve ser confirmado fisicamente. O rosbridge
precisa estar ativo em `ws://localhost:9090`.