# Validação no Isaac Sim com o iw_hub

O Isaac Sim carrega o robô local e o galpão escolhido para o ensaio. O LiDAR dianteiro mede o ambiente. A odometria integra as velocidades das rodas lidas das juntas simuladas. No modo de integração, a cena fornece o relógio, recebe velocidades e registra o contorno do robô projetado no plano do chassi. O SLAM, o Nav2 e a aplicação de entregas rodam no workspace ROS 2.

## Windows nativo com Pixi

Abra o PowerShell na raiz do repositório. Na primeira execução, compile o workspace com `.\run-mvp.ps1 -CompilarRos`. O build das interfaces ROS requer o MSVC Build Tools com o workload de C++. O launcher usa por padrão o manifesto em `C:\IsaacSim-ros_workspaces\jazzy_ws\pixi.toml`. Se a instalação estiver em outro local, passe `-ManifestoPixi` com o caminho do arquivo.

Abra a cena e o console de mapeamento no mesmo terminal com `.\run-mvp.ps1 -Mapa Empilhadeiras -ModoRos mapping`. O launcher conecta o ROS ao roteador Zenoh da cena e usa o `platform.yaml` publicado pelo Isaac. Aguarde o primeiro mapa no RViz. No console, use `s` para consultar o diagnóstico, `e` para habilitar e `a` para iniciar a exploração. Use `p` para parar, `m` para assumir pelo teclado e `v` para salvar. Use `q` para encerrar.

Para usar o mesmo mapa numa missão, abra `.\run-mvp.ps1 -Mapa Empilhadeiras -ModoRos operation -MapaRos .\maps\fabrica\map.yaml`. Coloque a pose inicial no RViz antes de habilitar e siga o [guia de estações](missions.md).

Se aparecer `Serviço indisponível: /exploration/start`, encerre a sessão, confirme que o checkout contém `frontier_explorer` e recompile com `.\run-mvp.ps1 -CompilarRos`. O console é executado do checkout e o ROS carrega o launch e o executável da pasta `install`. Após atualizar a branch, recompile para colocar os dois no mesmo estado. Se o serviço ainda estiver ausente, abra o arquivo `.runtime/sessions/*-mapping.log` indicado no terminal e procure pelo primeiro erro do `frontier_explorer`.

Se o launcher listar pacotes ausentes, complete as dependências do Nav2 e do SLAM Toolbox no ambiente Jazzy que o Pixi está usando. [Instalação nativa ROS 2 no Isaac Sim](https://docs.isaacsim.omniverse.nvidia.com/6.1.0/installation/install_ros.html)

## Abrir somente a cena

No Windows, use a instalação Isaac Sim e o ambiente Pixi Jazzy descritos no [guia do cenário](../robot-fabric-isaac/README.md). Na raiz, execute `.\run-mvp.ps1 -Mapa Empilhadeiras -SomentePlataforma`. Espere o log indicar que a cena está em Play. A pasta `runs` da sessão contém `platform.yaml`, `footprint.json`, `zenoh-endpoint.txt` e os logs do bridge e da odometria.

A opção `-SomentePlataforma` inicia a cena, a odometria, o TF do LiDAR e o roteador Zenoh. O mapeamento e a entrega são iniciados pelo bringup principal. Para repetir a demonstração anterior com ArUco, abra o mesmo script sem a opção.

| Interface | Sinal esperado |
| --- | --- |
| `/clock` | Tempo avança com o Isaac em Play. |
| `/scan_front` | Varreduras do LiDAR no referencial `lidar_front`. |
| `/wheel_states` | Velocidades simuladas das duas rodas. |
| `/odom` e `/tf` | Odometria e transformação `odom → base_link` produzidas pelas juntas. |
| `/tf_static` | Extrínseca `base_link → lidar_front` do cenário. |
| `/cmd_vel` | Entrada de velocidade para o grafo de acionamento do iw_hub. |

## Conectar o workspace ROS 2

Carregue ROS 2 Jazzy, Nav2, SLAM Toolbox e o workspace neste terminal. Configure `ROS_DOMAIN_ID=41`, `RMW_IMPLEMENTATION=rmw_zenoh_cpp` e a sessão Zenoh para conectar ao endereço em `zenoh-endpoint.txt`. O override segue o formato `connect/endpoints=["tcp/127.0.0.1:PORTA"];scouting/multicast/enabled=false`. O roteador lançado pelo PowerShell escuta em loopback. O ambiente do Nav2 precisa alcançar esse loopback. Se estiver em WSL ou em outra máquina, comprove a descoberta dos tópicos antes de iniciar o bringup. Use um único Isaac em Play por sessão.

1. Em Bash, execute `./scripts/robot.sh check CAMINHO/platform.yaml mapping` com a base parada. Confirme amostras de relógio, LiDAR, odometria e TF.
2. Abra `./scripts/robot.sh session CAMINHO/platform.yaml mapping`. Habilite com `e`, inicie com `a` e acompanhe o mapa. Se precisar assumir pelo teclado, use `m`. Ao parar, use `v` para salvar, por exemplo, `maps/fabrica/map`.
3. Encerre o bringup de mapeamento com `q`. Para operar, use `./scripts/robot.sh session CAMINHO/platform.yaml operation maps/fabrica/map.yaml`. Informe a pose inicial no RViz antes de habilitar. Siga o [guia de estações](missions.md).
4. Grave uma entrega nominal e repita com uma barreira na passagem, antes de o robô chegar a ela. Execute `python scripts/isaac_obstacle.py CAMINHO_DA_SESSAO block --ahead 3` a partir de um terminal com acesso à pasta da sessão. Use `reset_block` para remover a barreira. A escolha da posição precisa deixar livre uma rota alternativa no galpão.

O PowerShell usa o mesmo supervisor Python. Em um terminal ROS nativo Windows com as dependências e o workspace carregados, execute `python scripts/session.py session CAMINHO/platform.yaml mapping` ou `python scripts/session.py session CAMINHO/platform.yaml operation CAMINHO/map.yaml`. Use um caminho acessível ao processo ROS para o perfil e mantenha `footprint.json` ao lado dele. Observe as [evidências pedidas em cada ensaio](validation.md).

Na exploração, o SLAM publica a ocupação e o nó de fronteiras seleciona uma pose em piso conhecido com espaço para o robô. O Nav2 planeja e executa cada trecho. A rodada termina quando deixa de encontrar uma fronteira alcançável e você pode salvar o mapa ou reposicionar o robô para tentar outra região. [Método de fronteiras de Yamauchi](https://doi.org/10.1109/CIRA.1997.613851)

A câmera e as etiquetas ArUco permanecem no cenário original. Nesta integração, o cadastro de estações usa as poses localizadas em `map` e confirmadas pelo operador. Consulte os [tutoriais ROS 2 no Isaac Sim](https://docs.isaacsim.omniverse.nvidia.com/6.0.0/ros2_tutorials/ros2_landing_page.html) e a [referência do SLAM Toolbox](https://doi.org/10.21105/joss.02783).
