# Guia de operação

Execute os comandos na raiz do projeto. Consulte o [README](README.md) para
instalação e pré-requisitos.

## Planejar com a mão direita do Kinect

1. Conecte o Kinect, ligue o UR3 em modo remoto e inicie o programa External
   Control. Na primeira utilização, construa as imagens:

   ```bash
   docker compose build
   docker compose --profile kinect-dev build kinect-dev
   ```

2. No **terminal 1**, inicie o Kinect, o driver do UR3, rosbridge e MCP:

   ```bash
   ./shell/start_integrated.sh
   ```

   Aguarde o Kinect terminar de iniciar e o driver conectar. O UR3 é acessado
   no IP `192.168.1.102`; mantenha este terminal aberto.

3. No **terminal 2**, com o mesmo `ROS_DOMAIN_ID` do terminal 1, execute:

   ```bash
   source /opt/ros/humble/setup.bash
   python3 scripts/robots/ur3/real/execute_hand_trajectory.py --capture-hand --countdown 10
   ```

   Durante a contagem, posicione a mão diante do Kinect, fora do alcance do
   robô. O script captura a posição e apenas simula; `SIMULACAO` confirma
   que nenhum movimento foi enviado.

4. Para encerrar, pressione **Ctrl+C** no terminal 1.

**Segurança:** mantenha pessoas fora do alcance do robô. O alvo é capturado
uma vez, não acompanha a mão. A calibração é aproximada e o movimento real
com mão capturada ainda não foi validado. `APROVADO` não garante segurança.

Se não houver rastreamento, confira os logs:

```bash
docker compose --profile kinect-dev logs -f kinect-dev
```

## Calibrar o Kinect em relação ao UR3 (quando necessário)

1. Com o robô parado, meça da base do UR3 até a lente do Kinect: `x`, `y`,
   `z` em metros e `roll`, `pitch`, `yaw` em radianos, no referencial
   `base_link`.
2. Atualize os `default_value` desses parâmetros em
   [`static_camera_to_robot_tf.launch.py`](ros2_ws/src/ros2_kinect_openni/launch/static_camera_to_robot_tf.launch.py).
3. Reinicie o inicializador integrado. Se usar `--prod`, reconstrua antes:

   ```bash
   docker compose --profile kinect-prod build kinect-prod
   ```

4. Com a sessão iniciada, confira a TF e siga as instruções de medição com o
   robô parado e pessoas fora de seu alcance:

   ```bash
   source /opt/ros/humble/setup.bash
   ros2 run tf2_ros tf2_echo base_link k1
   # Ctrl+C; em seguida:
   python3 shell/validate_calibration_walk.py --step 1.0 --countdown 30
   ```

O teste verifica deslocamentos relativos, **não a posição absoluta**. Compare
também pontos físicos conhecidos. Eixos, medições e limitações estão no
[guia de calibração](documentos/kinect/README.md#integração-com-o-ur3-sem-aruco-calibração-manual-da-câmera--mão-detectada).
