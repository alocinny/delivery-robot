# Arquitetura e contratos

```mermaid
flowchart LR
  USD[Isaac Sim: USD, física, sensores, atuação] -->|clock, scan, odom, TF| ROS[ROS 2 Bridge / DDS]
  ROS --> SLAM[SLAM Toolbox: modo mapping]
  ROS --> LOC[AMCL: modo operation]
  SLAM --> MAP[Ocupação e posegraph salvos]
  MAP --> LOC
  ROS --> NAV[Nav2: planner, MPPI, costmaps, behaviors]
  LOC --> NAV
  NAV -->|cmd_vel| ROS
  ROS --> USD
  OPS[Operador / cliente] --> MISS[Gerenciador de entregas]
  MISS -->|NavigateToPose| NAV
  MISS --> ST[Estações semânticas JSON]
```

O Isaac Sim não importa missões/navegação; os nodes ROS não importam Isaac.
O script de inicialização do simulador é o único código que importa sua API.
A lógica de missão conhece apenas poses no mapa e a action Nav2. O estado em
`core.py` não depende sequer de ROS. Não há factories nem hierarquias de robôs.

## TF: um publicador por aresta

```mermaid
graph LR
 map -->|SLAM OU AMCL| odom
 odom -->|odometria do bridge| base_link
 base_link -->|TF físico do bridge| lidar_frame
```

O bridge publica o TF real do modelo, incluindo sensores. Não inicializamos um
`robot_state_publisher` com uma geometria fictícia, nem outro publicador de
`odom -> base_link`. Se uma futura variante usar URDF/Xacro e robot_state_publisher,
remova do bridge as mesmas arestas estáticas/articuladas. TF de roda/atuador pode
existir fora desse esquema mínimo; não interessa à missão.

Todos os nodes temporais usam `use_sim_time=true`. `/clock` vem exclusivamente do
simulador, sensores usam o mesmo relógio. Deadlines de confirmação/cancelamento
usam tempo monotônico real para também expirar com simulação pausada.
Reiniciar o relógio requer reiniciar consumidores e relocalizar o robô.

## Tópicos

| Nome / tipo | Produtor → consumidor | Semântica, frequência e QoS |
| --- | --- | --- |
| `/clock` `rosgraph_msgs/Clock` | Isaac → ROS | Tempo de simulação a cada passo; assinatura best effort, volatile |
| `/scan` `sensor_msgs/LaserScan` | sensor Isaac → SLAM/AMCL/costmaps | Referencial do sensor, stamp de aquisição; referência >=5 Hz; sensor data best effort, volatile |
| `/odom` `nav_msgs/Odometry` | Isaac → Nav2/diagnóstico | Pose e twist em odom/base_link, stamp simulado; referência >=20 Hz; consumidores toleram best effort |
| `/tf` `tf2_msgs/TFMessage` | bridge + SLAM ou AMCL → TF | Dinâmico, timestamp simulado, QoS padrão TF |
| `/tf_static` `tf2_msgs/TFMessage` | bridge → TF | Arestas fixas, reliable e transient local |
| `/map` `nav_msgs/OccupancyGrid` | SLAM ou map_server → RViz/Nav2 | Mapa estimado; reliable, transient local; não é cadastro de estações |
| `/cmd_vel` `geometry_msgs/Twist` | teleop OU saída final Nav2 → bridge | m/s e rad/s; reliable volatile, ~20 Hz; um controlador ativo |
| `/initialpose` `geometry_msgs/PoseWithCovarianceStamped` | RViz → AMCL | Pose no mapa, reliable volatile, por evento |
| `/delivery/status` `std_msgs/String` | missão → observador | Estado atual em transições; reliable volatile depth 10; resultado oficial pela action |

Para os perfis atuais o contrato de atuação é Twist não stamped. Todos os
produtores Nav2 configuráveis usam `enable_stamped_cmd_vel=false`; confira o tipo
real com `ros2 topic info /cmd_vel -v` após atualizar os binários Jazzy.
Nunca mantenha teleop publicando durante uma missão. Arbitragem de comando e
parada de emergência física estão fora deste protótipo.

## Serviços e actions

| Interface | Servidor | Uso |
| --- | --- | --- |
| `/navigate_to_pose` `nav2_msgs/action/NavigateToPose` | bt_navigator | Meta, feedback de distância, cancelamento e resultado oficiais |
| `/deliver` `robot_fabric_interfaces/action/Deliver` | mission_server | origem/destino; feedback estado/distância; resultado success/message |
| `/stations/register` `robot_fabric_interfaces/srv/RegisterStation` | mission_server | Nome e PoseStamped map planar; atualiza e persiste |
| `/stations/list` `robot_fabric_interfaces/srv/ListStations` | mission_server | Arrays paralelos nomes/poses, ordenados |
| `/delivery/confirm_pickup` e `/delivery/confirm_dropoff` `std_srvs/srv/Trigger` | mission_server | Confirmação lógica apenas na etapa correspondente |
| `/slam_toolbox/serialize_map` `slam_toolbox/srv/SerializePoseGraph` | slam_toolbox | Salva grafo para retomar SLAM |

Interfaces próprias existem porque NavigateToPose não representa duas estações,
confirmações e o ciclo de entrega; os serviços padrões não carregam nomes e poses
de estações. Não usamos JSON dentro de mensagens ROS para substituir tipos.

## Concorrência e falhas

Uma entrega ativa; sem fila. Goal callback reserva a missão sob lock e copia as
estações; reconfigurar uma estação não muda uma entrega em andamento. Um executor
com quatro threads e callback group reentrante permite respostas de Nav2,
confirmações e cancelamento enquanto a execução aguarda eventos. Não há spin
aninhado nem espera bloqueante no executor de thread única.

Cancelamento e timeout cancelam a meta Nav2 e aguardam seu resultado terminal.
Se a aceitação/cancelamento remoto não puder ser confirmado, o servidor bloqueia
novas entregas (`uncertain`) até inspeção e reinício. Isso evita sobrepor uma nova
meta a outra de estado desconhecido; não equivale a uma parada de emergência.
Falha de navegação aborta a entrega; recuperações locais são responsabilidade do
BT padrão Nav2. A missão não inventa retry infinito nem planeja caminhos.
