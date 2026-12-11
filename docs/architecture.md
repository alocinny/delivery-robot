# Arquitetura do Delivery Robot

O gerenciador de entregas trabalha com nomes de estações e poses no mapa. Ele envia uma pose por vez pela action `NavigateToPose`. A chegada retira o pedido da etapa de navegação e abre uma confirmação no console. A confirmação de coleta libera a segunda perna. A de retirada encerra o pedido.

```mermaid
flowchart TD
    Base["Base ou Isaac Sim"]
    Loc["SLAM Toolbox ou AMCL"]
    Nav["Nav2"]
    Mission["Gerenciador de entregas"]
    Operator["Console"]
    Monitor["Suavização e Collision Monitor"]
    Gate["Bloqueio de movimento"]
    Base -->|LiDAR e odometria| Loc
    Base -->|LiDAR e odometria| Nav
    Loc -->|Mapa e pose| Nav
    Operator -->|Pedido e confirmações| Mission
    Mission -->|Destino e cancelamento| Nav
    Nav -->|Velocidade planejada| Monitor
    Monitor -->|Velocidade filtrada| Gate
    Gate -->|Comando final| Base
    Gate -->|Estado da base| Mission
```

| Pacote | Responsabilidade |
| --- | --- |
| `robot_fabric_description` | Valida o perfil da plataforma e traduz dimensões, alcance e limites em parâmetros de navegação. |
| `robot_fabric_bringup` | Compõe os processos, configura o relógio e vincula as estações à revisão do mapa. |
| `robot_fabric_navigation` | Coordena SLAM, AMCL, planejamento, controle, colisão e bloqueio de movimento. |
| `robot_fabric_missions` | Persiste estações, arbitra o pedido em curso e acompanha as duas pernas. |
| `robot_fabric_interfaces` | Define a action de entrega e os serviços de estações. |
| `robot_fabric_sim` | Fornece o cenário Gazebo, o bridge e o diagnóstico de dados e transformações. |

O modo de mapeamento usa SLAM Toolbox para produzir o mapa e Nav2 para executar metas escolhidas pelo explorador de fronteiras. O planejador usa o mapa em atualização e restringe os planos ao espaço conhecido. A troca entre exploração e teleoperação aguarda o término confirmado da meta corrente. Os comandos de ambos os modos passam pelo suavizador, pelo Collision Monitor e pelo bloqueio de movimento antes de chegar à base. [Yamauchi, exploração baseada em fronteiras](https://doi.org/10.1109/CIRA.1997.613851)

## Contrato com a plataforma

O launch `robot_fabric.launch.py` recebe o perfil da plataforma. O mesmo grafo de aplicação atende SITL e hardware em cada modo de operação. O perfil fornece o relógio, o tópico do LiDAR, o contorno, os limites de velocidade e a identificação do consumidor de comandos quando disponível. O Isaac Sim e o driver da base inicializam seus próprios dispositivos e adaptam seus sinais para o contrato ROS abaixo.

O SLAM Toolbox publica `map → odom` durante o levantamento. Na operação com mapa salvo, o AMCL assume essa transformação. O driver ou bridge publica `odom → base_link`. A descrição da plataforma liga `base_link` ao referencial do LiDAR. Cada transformação deve ter uma única fonte.

| Interface | Tipo | Uso |
| --- | --- | --- |
| `/scan` ou `/scan_front` no Isaac | `sensor_msgs/msg/LaserScan` | Percepção para SLAM, AMCL, mapas de custo e monitor de colisão. |
| `/odom` | `nav_msgs/msg/Odometry` | Pose relativa e velocidade estimadas pelo movimento da base. |
| `/clock` | `rosgraph_msgs/msg/Clock` | Tempo em simulação. A base física usa o relógio do sistema. |
| `/cmd_vel_nav` | `geometry_msgs/msg/Twist` | Entrada do suavizador no modo de operação. |
| `/cmd_vel_explore` e `/cmd_vel_teleop` | `geometry_msgs/msg/Twist` | Entradas autônoma e manual no mapeamento. O explorador seleciona uma e publica em `/cmd_vel_mapping` para o suavizador. |
| `/cmd_vel_smoothed` e `/cmd_vel_monitored` | `geometry_msgs/msg/Twist` | Estágios intermediários de comando. |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Comando final do `motion_gate` ao driver ou bridge. |
| `/robot/enable_motion` | `std_srvs/srv/SetBool` | Solicitação de habilitação ou bloqueio pelo operador. |
| `/robot/inhibit_motion` | `std_srvs/srv/Trigger` | Bloqueio até reiniciar a sessão quando o término da navegação é incerto. |
| `/robot/motion_status` | `std_msgs/msg/String` | Estado da cadeia de movimento. |
| `/deliver` | `robot_fabric_interfaces/action/Deliver` | Pedido, estado e resultado da entrega. |

A árvore do Nav2 solicita um novo plano a 1 Hz enquanto o controlador acompanha o caminho. Se o mapa de custo indicar passagem alternativa, a árvore pode substituir o plano. Uma rota indisponível pode encerrar a perna com falha. O Collision Monitor limita comandos em função das leituras mais recentes.

A base começa bloqueada. A habilitação verifica dados recentes, TF, ciclo de vida dos nós e existência do consumidor de velocidade. A perda desses sinais volta a bloquear o movimento. Um comando vencido produz velocidade zero. Se o término de uma meta ficar incerto, o gerenciador bloqueia novas entregas e solicita a inibição do movimento. O watchdog e a parada independente pertencem à plataforma física.

## Referências

- Macenski et al. *Robot Operating System 2: Design, architecture, and uses in the wild*. Science Robotics, 2022. [DOI](https://doi.org/10.1126/scirobotics.abm6074)
- Macenski e Jambrecic. *SLAM Toolbox: SLAM for the dynamic world*. Journal of Open Source Software, 2021. [DOI](https://doi.org/10.21105/joss.02783)
- Macenski et al. *A survey of modern & capable mobile robotics algorithms in ROS 2*. Robotics and Autonomous Systems, 2023. [Artigo](https://arxiv.org/abs/2307.15236)
- Open Robotics. [REP 105](https://www.ros.org/reps/rep-0105.html)
- Nav2 Jazzy. [Integração com Gazebo](https://docs.nav2.org/jazzy/configuration_and_development/first_time_robot_setup_guide/gazebo/) e [Collision Monitor](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/collision_monitor/configuring_collision_monitor_node/)
