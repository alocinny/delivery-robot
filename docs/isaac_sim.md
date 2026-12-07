# A cena no Isaac Sim

No MVP, o launcher abre o modelo local do iw_hub e carrega o galpão escolhido pelo operador. A cena traz um acionamento diferencial, um LiDAR frontal e uma câmera apontada para o chão. O bridge entrega as leituras ao ROS 2 e recebe os comandos de velocidade que movem as rodas.

O LiDAR mede as distâncias até o que estiver ao redor do robô. O SLAM Toolbox reúne essas leituras ao longo do percurso para formar o mapa. A câmera tem outra função na mesma sessão. Ela lê o ID das placas no piso para que o operador possa associar um setor a uma área de parada.

O fluxo em `src/` usa uma cena preparada à parte, com a plataforma e os sensores descritos no [perfil Carter](platforms.md). O script `scripts/run_isaac.py` abre um USD, habilita o bridge e inicia a simulação. Nessa cena, o grafo publica `/clock`, `/scan`, `/odom` e as transformações do robô e recebe um `geometry_msgs/Twist` em `/cmd_vel`.
