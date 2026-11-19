# Caminhos de compatibilidade

O workspace ROS foi movido para [`../ros2_ws/`](../ros2_ws/), as imagens e
configurações Docker para [`../docker/`](../docker/) e os scripts para
[`../shell/`](../shell/). Os antigos scripts de inicialização em `shell/`
continuam encaminhando para os novos.

A documentação completa está em
[`../documentos/kinect/README.md`](../documentos/kinect/README.md); execute os
comandos de build a partir da raiz do repositório, não mais deste diretório.
O comando antigo `docker build ... kinect/` não é compatível; use os comandos
de build via Compose documentados no README principal.
