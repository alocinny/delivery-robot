# Escolha e integração da base física

A primeira integração prevê uma base diferencial com interface de velocidade, odometria e LiDAR 2D. Peça ao fabricante para demonstrar os sinais e a resposta à perda de comunicação antes da compra. Uma plataforma que expõe apenas destinos de alto nível exige um adaptador para a API de missões do fabricante.

| Item | Evidência a pedir ao fornecedor |
| --- | --- |
| Movimento | Driver ROS 2 Jazzy ou SDK documentado com comando de velocidade linear e angular. Identifique quem ganha prioridade na seleção do modo local ou remoto. |
| Odometria | Posição, orientação, velocidade e marca de tempo. Confirme unidades, eixos, taxa e covariância. |
| LiDAR 2D | Dados com marca de tempo e montagem calibrável. Confira cobertura, zonas cegas e altura do plano em relação à base e à carga. |
| Perda de comunicação | Watchdog nativo que interrompa o movimento na perda do comando. O perfil de ensaio admite até 0,5 s como limite de configuração e exige medição em bancada. |
| Proteções | Parada independente, limites de uso com carga e documentação de frenagem para as condições de piso e circulação previstas. |

## Integração

1. Use a montagem de bancada indicada pelo fabricante. Suba driver e LiDAR no mesmo domínio ROS com os atuadores inibidos pelo procedimento de bancada.
2. Adapte a API do fornecedor para publicar `/scan`, `/odom` e `odom → base_link`. Configure `base_link → laser` com a transformação medida. Faça o driver consumir `/cmd_vel` e mantenha o watchdog nativo. [Contrato ROS](architecture.md)
3. Copie [hardware.example.yaml](../src/robot_fabric_description/platforms/hardware.example.yaml) e preencha modelo, nome ROS do nó que consome a velocidade, contorno com carga, alcance e limites iniciais. Use valores estabelecidos para a montagem que será ensaiada.
4. Abra `./scripts/robot.sh session /caminho/base.yaml mapping`. Confira sinais e referenciais antes de habilitar. Siga o [roteiro de bancada](validation.md) antes de fazer o levantamento.
5. Depois de salvar o mapa pelo console, abra `./scripts/robot.sh session /caminho/base.yaml operation maps/fabrica/map.yaml`. Informe a pose inicial no RViz e confira a localização antes de habilitar.

O perfil Gazebo descreve o modelo local. O perfil Carter atende cenas externas integradas ao workspace ROS 2. O iw_hub mantém o perfil de sua própria demonstração. O primeiro ensaio usa um robô por domínio ROS. O mesmo comando `robot.sh session PERFIL.yaml` recebe a configuração real ou SITL. O perfil real seleciona tempo de sistema e os limites medidos. O perfil SITL seleciona o relógio simulado e as propriedades da cena.

A circulação em área produtiva depende da avaliação de riscos e da verificação das proteções com o fabricante e a equipe da fábrica. A [ISO 3691-4:2023](https://www.iso.org/standard/83545.html) trata de requisitos e verificação de veículos industriais sem condutor.
