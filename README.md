# Delivery Robot

Quando uma peça precisa sair do recebimento e chegar à montagem, alguém tem de interromper o trabalho para buscá-la. O Delivery Robot estuda como uma base móvel pode assumir esse trajeto. O operador escolhe as estações, coloca a carga quando o robô chega à coleta e confirma a retirada no destino.

A aplicação usa ROS 2 Jazzy. O SLAM Toolbox constrói o mapa a partir do LiDAR e da odometria. Em operação, o AMCL estima a pose no mapa e o Nav2 atualiza o plano conforme detecta obstáculos. A mesma aplicação recebe dados do Isaac Sim, do Gazebo ou do driver da base física.

No Linux, o comando `./scripts/robot.sh session PERFIL.yaml mapping` é o mesmo para a simulação e a base física. Para operar com um mapa salvo, use `./scripts/robot.sh session PERFIL.yaml operation MAPA.yaml`. O perfil seleciona o relógio, o LiDAR, a geometria e os limites de movimento.

## Validação no Isaac Sim

Use o iw_hub e o galpão do projeto como referência. No Windows, compile com `.\run-mvp.ps1 -CompilarRos` e abra a cena com o console de mapeamento usando `.\run-mvp.ps1 -Mapa Empilhadeiras -ModoRos mapping`. O Isaac publica as leituras do LiDAR dianteiro e o relógio. A odometria é calculada com as velocidades medidas nas juntas. A sessão registra a geometria do modelo em `footprint.json`. Com o primeiro mapa no RViz, use `e` para habilitar, `a` para explorar, `p` para parar e `v` para salvar.

No ambiente ROS 2 Jazzy com Nav2 e acesso à sessão do Isaac, compile com `./scripts/robot.sh build` e siga o [guia de integração](docs/isaac_sim.md). Ele cobre mapeamento, operação com mapa salvo e um ensaio de replanejamento com a barreira do cenário.

A [demonstração original](robot-fabric-isaac/README.md) continua executável pelo PowerShell no Windows. O Gazebo é uma opção adicional para inspecionar o contrato ROS em Linux.

## Base física

O perfil de referência é uma base diferencial com LiDAR 2D, odometria e interface de velocidade exposta pelo fabricante. Confira esses requisitos antes de escolher o robô. A validação física começa pelo driver, pela calibração e pelo teste de bancada. [Escolha e integração da plataforma](docs/platforms.md)

- [Arquitetura e interfaces ROS](docs/architecture.md)
- [Operação e estações](docs/missions.md)
- [Ambiente, build e testes](docs/versions.md)
