# Interfaces da demonstração iw_hub

| Interface | Tipo | Uso |
|---|---|---|
| /clock | rosgraph_msgs/msg/Clock | Tempo simulado de Isaac, SLAM, RViz e controle |
| /cmd_vel | geometry_msgs/msg/Twist | Comando diferencial para DriveGraph |
| /odom | nav_msgs/msg/Odometry | Pose e confirmação de parada antes de manipular a carga |
| /scan_front | sensor_msgs/msg/LaserScan | Varredura em lidar_front usada pelo SLAM, pelo planejador e pela proteção frontal |
| /map | nav_msgs/msg/OccupancyGrid | Grade produzida pelo SLAM Toolbox a 0,05 m/célula |
| /goal_pose | geometry_msgs/msg/PoseStamped | Meta de navegação |
| /plan e /trail | nav_msgs/msg/Path | Plano corrente e percurso medido no referencial map |

O SLAM publica map → odom. O grafo do iw_hub publica odom → chassis. O launch do projeto inicia chassis_lidar_front em /tf_static, com translação (0,283198; 0,018104; 0,180890) m e orientação identidade. O controle solicita as transformações no timestamp de /scan_front. A transformação original world → odom fica em um tópico de diagnóstico separado para preservar a árvore TF.

O projeto usa o domínio ROS 41 e o transporte rmw_zenoh_cpp. O workspace Jazzy fornece as bibliotecas e executáveis. O Isaac usa seu próprio Python e carrega as bibliotecas de comunicação do Jazzy. Os perfis Carter da cópia local de delivery-robot usam base_link e /scan. A demonstração carrega a configuração do iw_hub e o grafo ROS da cena local.

O diretório de cada execução contém as requisições e confirmações do acoplamento, do bloqueio e da entrega. O estado da simulação fica na camada de sessão USD. O A* recebe a grade e os retornos do laser. A posição do bloqueio permite verificar a mudança de travessia depois do cálculo do caminho.
