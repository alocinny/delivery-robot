# Arquitetura dos pacotes ROS 2

Os pacotes de `src/` compõem o fluxo Robot Fabric com Nav2. Nesse fluxo, o gerenciador de entregas trabalha com nomes de estações e pede ao Nav2 que leve o robô até cada pose. O [MVP com o iw_hub](../robot-fabric-isaac/README.md) roda a partir de outro launcher e calcula seus caminhos com A* sobre o mapa da sessão.

| Pacote | O que faz |
| --- | --- |
| `robot_fabric_description` | Guarda os perfis de plataforma, sensores e limites de movimento |
| `robot_fabric_bringup` | Escolhe a plataforma e inicia o modo de mapeamento ou de operação |
| `robot_fabric_navigation` | Organiza os parâmetros do SLAM Toolbox, do Nav2 e do RViz |
| `robot_fabric_missions` | Guarda as estações e acompanha coleta e entrega |
| `robot_fabric_interfaces` | Define os serviços de cadastro e a action de entrega |

No modo de mapeamento, o SLAM Toolbox transforma as leituras de `/scan` em uma grade de ocupação. No modo de operação, o Nav2 recebe o mapa salvo e o AMCL estima a posição do robô nele. A cena fornece `/clock`, `/scan` e `/odom`; o Nav2 devolve os comandos de movimento em `/cmd_vel`.

O SLAM Toolbox ou o AMCL publica a ligação entre `map` e `odom`, conforme o modo ativo. O bridge publica a ligação entre `odom` e `base_link`, além dos referenciais dos sensores. A missão usa poses no mapa e envia um destino por vez pela action `/navigate_to_pose`.
