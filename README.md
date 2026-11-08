# Robot Fabric · delivery-robot

Workspace ROS 2 para entregas em fábrica, com navegação desacoplada da plataforma.
O nome do repositório GitHub permanece `delivery-robot`; os pacotes usam `robot_fabric_*`.

**Estado:** implementação inicial. Missões, persistência de estações, seleção de perfis,
launch de SLAM/Nav2 e diagnósticos estão implementados. Movimento no Isaac Sim,
mapa por sensores e entrega física simulada ainda dependem de validação com GPU.
Consulte os resultados efetivamente executados em [docs/validation.md](docs/validation.md).
**Verificado aqui:** 6 pacotes próprios compilados e 30 testes aprovados, incluindo
actions e serviços ROS reais com um Nav2 substituto de teste. O build da imagem
completa ainda exige liberar `packages.ros.org` na rede deste ambiente.

Não existe código anterior/CoppeliaSim neste checkout: o repositório estava sem commits.

## Stack e instalação

Alvo: **ROS 2 Jazzy / Ubuntu 24.04** para os processos ROS; **Isaac Sim 5.1.0**
em processo/máquina independente. Nav2 e SLAM Toolbox da distribuição Jazzy.
Fontes verificadas, ressalvas e requisitos: [docs/versions.md](docs/versions.md).
O host Debian não recebe pacotes Ubuntu: use o contêiner.

```bash
# Na raiz do repositório, host com Docker:
./scripts/container.sh
# Dentro do contêiner, em /ws:
./scripts/build_and_test.sh
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=42
```

O Dockerfile fixa o digest da imagem base; os pacotes apt recebem correções Jazzy.
Não é um lock de todas as versões binárias. O contêiner monta o workspace e mantém
build/install/log no host. Cada terminal ROS precisa fazer os dois `source` acima.
Sem GPU é possível compilar, testar missões e inspecionar launch; isso não valida o simulador.
Em Ubuntu 24.04 nativo, instale os mesmos pacotes listados no Dockerfile e execute o script.

## Primeiro fluxo vertical

1. Prepare uma cena com a plataforma provisória, bridge e sensores seguindo
   [docs/isaac_sim.md](docs/isaac_sim.md). Pressione Play. Não gere mapas pela geometria USD.
2. Antes de mapear, valide os streams reais:

   ```bash
   ros2 run robot_fabric_sim check_bridge
   ros2 launch robot_fabric_bringup robot_fabric.launch.py mode:=mapping
   # Em outro terminal: condução supervisionada (controle ativo apenas neste terminal).
   ros2 run teleop_twist_keyboard teleop_twist_keyboard
   ```

3. Dirija observando o LiDAR e o mapa no RViz. Salve **ocupação e posegraph**:

   ```bash
   python3 scripts/save_map.py /ws/maps/factory
   ```

   Para continuar o mapeamento, pare o launch anterior e inicie com
   `mode:=mapping posegraph:=/ws/maps/factory`. O robô deve estar na pose inicial
   do grafo (`map_start_at_dock`); relocalização arbitrária do grafo não está implementada.
4. Pare o modo mapping e a teleoperação. Inicialize a operação:

   ```bash
   ros2 launch robot_fabric_bringup robot_fabric.launch.py \
     mode:=operation map:=/ws/maps/factory.yaml
   ```

5. No RViz, informe a pose inicial AMCL com **2D Pose Estimate**. Verifique TF e
   sensores com `ros2 run robot_fabric_sim check_bridge --ros-args -p require_map:=true`.
   Teste uma meta Nav2 antes da entrega. Não execute SLAM e AMCL simultaneamente.
6. Cadastre estações e solicite uma entrega conforme [docs/missions.md](docs/missions.md).

`rviz:=false` permite execução sem display. O contêiner padrão é para headless;
para RViz é necessário disponibilizar um display gráfico autorizado, ou executar RViz
na estação ROS da rede. Não é necessário instalar o simulador dentro deste contêiner.

## Organização

| Pacote | Responsabilidade concreta |
| --- | --- |
| `robot_fabric_description` | Manifestos coesos da plataforma, asset oficial e perfis herdados |
| `robot_fabric_sim` | Diagnóstico real de clock, sensores, odometria, movimento e TF |
| `robot_fabric_bringup` | Seleção de plataforma e composição dos modos |
| `robot_fabric_navigation` | Overlays dos parâmetros oficiais Nav2, SLAM e RViz |
| `robot_fabric_missions` | Estações persistentes, estados de entrega, cancelamento e Nav2 action client |
| `robot_fabric_interfaces` | Action de entrega e serviços de estações com tipos explícitos |

[Arquitetura e contratos](docs/architecture.md) · [Variantes e sensores](docs/platforms.md) ·
[Isaac Sim](docs/isaac_sim.md) · [Missões](docs/missions.md) · [Validação](docs/validation.md)

SLAM estima trajetória e mapa a partir de sensores. **Exploração autônoma não está
implementada**: será outro consumidor das ações Nav2, com arbitragem de metas,
sem alterar o gerenciador de entregas. A plataforma Carter e seus parâmetros são
provisórios, não uma escolha mecânica. Ackermann/omnidirecional requerem perfis,
controladores e adaptação próprios; não são suportados apenas trocando um nome.
