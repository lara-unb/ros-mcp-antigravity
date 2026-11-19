"""Publica uma tf estatica camera->robo medida manualmente (regua/esquadro).

Alternativa ao fluxo aruco_ros + easy_handeye2: use quando a pose da camera
em relacao a base do robo (ex.: base_link do UR3) ja for conhecida por
medicao fisica direta, dispensando a calibracao automatica por marcador.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # ======================================================================
    # COMO LER ESTES VALORES  (transformacao base_link -> k1)
    # ======================================================================
    # Estes numeros dizem ONDE esta o Kinect e PARA ONDE ele aponta, vistos
    # do frame base_link do UR3 (origem no centro da base do robo, Z=0 no
    # plano da mesa). Eixos de base_link, para quem esta de pe atras do robo
    # olhando para a FRENTE dele (o Kinect tambem olha nessa direcao):
    #     +X = DIREITA   (o Kinect esta deste lado; -X = ESQUERDA)
    #     +Y = FRENTE do robo (para longe da base, rumo a area de trabalho)
    #     +Z = para cima
    # Logo, o Kinect esta a DIREITA do robo (x > 0) e o robo esta a ESQUERDA
    # do Kinect.
    # CUIDADO: o x/y/z/roll/pitch/yaw abaixo sao eixos do ROBO (base_link),
    # nao do Kinect. O eixo x do proprio Kinect (frame k1) aponta para a
    # ESQUERDA dele, ou seja, para -X de base_link.
    # Atencao: o driver do UR3 tambem usa um frame `base` girado 180 graus em
    # Z em relacao a base_link (X_base = -X_base_link, Y_base = -Y_base_link).
    # Os scripts de planejamento do UR3 trabalham em `base`; esta tf e em
    # base_link.
    #
    # ---- Translacao: posicao da LENTE do Kinect (m) em base_link ----------
    #   x  LATERAL.  Distancia lateral da base do robo ate o Kinect.
    #      POSITIVO = Kinect a DIREITA do robo (negativo = a esquerda).
    #      Aumentar x desloca TODOS os pontos detectados para a DIREITA
    #      (+X) no referencial do robo.
    #   y  FRENTE/TRAS.  Negativo = Kinect ATRAS da base do robo (como na
    #      bancada: o Kinect olha por cima do robo, para a area a frente
    #      dele). Aqui -0,394 = a lente esta 39,4 cm atras do centro da base,
    #      ou seja, o robo esta 39,4 cm a FRENTE da lente. Aumentar y
    #      desloca todos os pontos detectados em +Y (para a frente do robo).
    #   z  ALTURA.  Altura da lente acima do plano Z=0 (tampo da mesa).
    #      Aumentar z sobe todos os pontos detectados.
    #
    # ---- Rotacao: orientacao do Kinect (rad) em base_link -----------------
    # Eixos do Kinect (frame k1, como publicado pelo nite2_tracker, ja com a
    # inversao de X): +x = ESQUERDA do Kinect, +y = CIMA, +z = PROFUNDIDADE
    # (para frente, para onde a lente olha). Ordem de aplicacao do ROS:
    # R = Rz(yaw) * Ry(pitch) * Rx(roll).
    # Os valores-base roll=1,5708 (90 graus) e yaw=3,1416 (180 graus) NAO sao
    # inclinacoes: apenas mapeiam os eixos do Kinect para base_link:
    #     x do Kinect -> -X de base_link   (esquerda do Kinect = -X)
    #     y do Kinect -> +Z de base_link   (cima = cima)
    #     z do Kinect -> +Y de base_link   (a lente olha para a frente do robo)
    # Para AJUSTAR, some pequenos desvios (em radianos; 0,01 rad ~ 0,6 grau)
    # a esses valores-base. A 1 m de distancia, 0,01 rad desloca ~1 cm.
    #   roll   (base 1,5708)  INCLINACAO PARA CIMA/BAIXO. Aumentar roll faz o
    #                         Kinect olhar mais para BAIXO; diminuir, para CIMA.
    #   pitch  (base 0,0)     INCLINACAO LATERAL do horizonte (giro em torno
    #                         do eixo de visao). Use se a camera esta
    #                         "torta" para um lado; positivo inclina a
    #                         direcao "cima" do Kinect para -X.
    #   yaw    (base 3,1416)  GIRO HORIZONTAL (esquerda/direita), visto de
    #                         cima. Aumentar yaw gira a direcao de visao para
    #                         -X (para a esquerda do Kinect).
    #
    # Medidas aproximadas, nao uma calibracao completa validada: supoe Kinect
    # nivelado e alinhado. Meca e valide posicao e orientacao antes de usar em
    # controle (ver shell/validate_calibration.py e o README).
    args = [
        DeclareLaunchArgument(
            'x', default_value='0.389',
            description='LATERAL (m): positivo = lente do Kinect a DIREITA '
                        'da base do robo (+X de base_link = direita).'),
        DeclareLaunchArgument(
            'y', default_value='-0.394',
            description='FRENTE/TRAS (m): negativo = Kinect atras da base do '
                        'robo (+Y = frente do robo).'),
        DeclareLaunchArgument(
            'z', default_value='0.44',
            description='ALTURA (m): lente do Kinect acima do plano Z=0 '
                        '(tampo da mesa).'),
        DeclareLaunchArgument(
            'roll', default_value='1.5708',
            description='Rotacao em torno de X (rad). Base 1,5708; aumentar '
                        'inclina o Kinect para BAIXO.'),
        DeclareLaunchArgument(
            'pitch', default_value='0.0',
            description='Rotacao em torno de Y (rad). Inclinacao LATERAL '
                        '(horizonte torto); base 0.'),
        DeclareLaunchArgument(
            'yaw', default_value='3.1416',
            description='Rotacao em torno de Z (rad). Giro HORIZONTAL; base '
                        '3,1416; aumentar gira o olhar para -X.'),
        DeclareLaunchArgument(
            'parent_frame', default_value='base_link',
            description='Frame do robo (ex.: base_link do UR3).'),
        DeclareLaunchArgument(
            'child_frame', default_value='k1',
            description='camera_frame do nite2_tracker (parametro camera_frame do no).'),
    ]

    static_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='camera_to_robot_static_tf',
        arguments=[
            '--x', LaunchConfiguration('x'),
            '--y', LaunchConfiguration('y'),
            '--z', LaunchConfiguration('z'),
            '--roll', LaunchConfiguration('roll'),
            '--pitch', LaunchConfiguration('pitch'),
            '--yaw', LaunchConfiguration('yaw'),
            '--frame-id', LaunchConfiguration('parent_frame'),
            '--child-frame-id', LaunchConfiguration('child_frame'),
        ],
    )

    return LaunchDescription(args + [static_tf_node])
