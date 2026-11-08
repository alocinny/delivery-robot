# Plataformas e sensores

Seleção: `platform:=carter_reference` ou `platform:=carter_short_range` no launch.
Os YAML ficam juntos em `robot_fabric_description/platforms`, com `extends` e
merge recursivo: a segunda configuração altera apenas alcance e velocidade.
O teste mostra a resolução dos dois perfis; não demonstra um segundo robô no Isaac.

O primeiro perfil usa o asset NVIDIA Carter provisoriamente. Os valores de
footprint/velocidade/alcance são hipóteses de integração: `geometry_verified=false`.
Meça o envelope do asset USD, incluindo sensores/projeções, e ajuste o footprint
antes de validar obstáculos/passagens. Não use esses valores em hardware real.
A fonte de geometria/juntas é o próprio asset USD; não há URDF fictício duplicando-o.

## Nova variante

1. Adicione um YAML com asset USD ou referências a URDF/Xacro e sua conversão USD.
   Mantenha dimensões, sensores, atuação e parâmetros de navegação nessa variante.
2. Exporte `map`, `odom`, `base_link` como referenciais da fronteira ROS desta
   integração inicial. A geometria interna pode usar outros links; a transformação
   deve preservar a pose física, sem alterar apenas o nome de um frame arbitrário.
3. Configure o bridge/driver para `/scan`, `/odom`, TF e a interface de atuação
   apropriada. O perfil declara o contrato; **não constrói automaticamente o
   OmniGraph nem configura o sensor dentro do Isaac**.
4. Para diferencial, MPPI DiffDrive e AMCL DifferentialMotionModel são adequados
   à referência. Para omnidirecional, selecione modelo Omni, limites laterais,
   modelo AMCL e comportamento de recuperação compatíveis. Para Ackermann,
   escolha planejador com restrição de curvatura, modelo MPPI Ackermann e raio
   mínimo, adaptação Twist/steering na fronteira e BT sem giro no próprio eixo.
   Esses caminhos ainda não têm perfis implementados/validados.
5. Execute build, testes, bridge checker e critérios de simulação. Nenhuma
   alteração em `robot_fabric_missions` deve ser necessária.

## Sensores

Trocar LiDAR 2D mantendo LaserScan e TF permite preservar SLAM/AMCL, com ajuste
conjunto de alcance, taxa e ruído no simulador, SLAM e costmaps. O perfil
short_range requer limitar o sensor físico simulado a 6 m; o YAML ROS sozinho
não modifica um RTX LiDAR. O overlay limita SLAM/costmaps para o mesmo alcance.

Câmeras/IMU/LiDAR 3D podem ser adicionados via sensor_msgs e TF. LiDAR 3D não é
entrada direta do SLAM Toolbox 2D: seria necessário converter para LaserScan
com pressupostos explícitos ou trocar o backend de SLAM/localização. IMU sem
fusão não melhora odometria automaticamente. Não criamos filtros ou sensores
vazios para antecipar essas opções.

Todas as variantes devem documentar o dono de cada TF e manter sensor stamps no
clock simulado. Uma mudança no mapa exige revisar as poses semânticas das estações;
o cadastro não transforma coordenadas entre mapas diferentes automaticamente.
