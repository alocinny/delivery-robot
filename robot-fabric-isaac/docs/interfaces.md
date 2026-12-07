# Como o iw_hub conversa com o ROS 2

O Isaac Sim publica o relógio da simulação e as leituras do LiDAR frontal e das juntas. Com o raio das rodas e a distância entre elas, o nó `wheel_odometry` calcula quanto o iw_hub andou e girou. O SLAM Toolbox usa a varredura frontal e as transformações para montar uma grade com células de 5 cm.

| Tópico | O que passa por ele |
| --- | --- |
| `/clock` | Tempo da simulação |
| `/wheel_states` | Leituras das juntas usadas pela odometria |
| `/odom` | Posição e velocidade estimadas pelas rodas |
| `/scan_front` | Distâncias medidas pelo LiDAR frontal |
| `/map` | Grade de ocupação produzida pelo SLAM Toolbox |
| `/cmd_vel` | Velocidades linear e angular enviadas ao acionamento do iw_hub |
| `/clicked_point` | Ponto escolhido no RViz com **Publish Point** |
| `/goal_pose`, `/plan`, `/trail` | Destino, rota e percurso exibidos no RViz |

O SLAM Toolbox liga `map` a `odom`. A odometria das rodas liga `odom` a `chassis`. A posição fixa do LiDAR é publicada pelo nó `chassis_lidar_front` em `/tf_static`. O planejador usa a transformação correspondente ao instante da leitura do laser.

A câmera faz parte da cena no Isaac Sim. O detector lê os pixels, reconhece as placas ArUco e grava as observações em `camera.json` na pasta da sessão. O processo de missão usa a pose estimada pelo ROS 2 para localizar as placas no mapa. Os nós trocam mensagens pelo Zenoh no domínio ROS 41.
