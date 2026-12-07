# Ambiente de execução

O MVP roda no Windows com Isaac Sim e ROS 2 Jazzy. O Pixi monta o ambiente dos processos ROS, como SLAM Toolbox e RViz. O Isaac Sim roda com o Python da própria instalação e carrega o bridge Jazzy para conversar com esses processos.

Os pacotes Robot Fabric em `src/` têm como referência o ROS 2 Jazzy no Ubuntu 24.04, com Nav2 e SLAM Toolbox da mesma distribuição. O Dockerfile na raiz prepara esse ambiente ROS. A integração de referência usa Isaac Sim 5.1.0 em uma instalação separada.
