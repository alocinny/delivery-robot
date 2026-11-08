# Isaac Sim: integração de referência

A integração requer uma instalação do Isaac Sim com GPU compatível e uma cena
com ROS 2 Bridge, sensores e atuação configurados. O repositório fornece os
perfis ROS, o runner e o diagnóstico; a cena USD deve ser preparada separadamente.
A validação integrada de movimento, SLAM e navegação permanece pendente.

## Preparar a cena em uma máquina com GPU

1. Instale Isaac Sim **5.1.0**, valide hardware/driver pelo Compatibility Checker.
   Use o bridge `isaacsim.ros2.bridge` e suas bibliotecas Jazzy compatíveis. Não
   exporte bibliotecas Python do Isaac para o processo rclpy do workspace.
2. Configure `ROS_DOMAIN_ID=42` nos dois processos antes de iniciá-los. Para
   máquina remota, habilite DDS no firewall/rede; compartilhar o ID não basta
   quando descoberta multicast/UDP é bloqueada. Teste inicialmente na mesma
   máquina. Evite misturar RMWs antes do primeiro teste de conectividade.
3. No Isaac, abra um exemplo oficial de navegação Carter ou importe o asset
   `Isaac/Robots/NVIDIA/Carter/carter_v1.usd` a partir do root de assets da versão
   instalada. Resolva o root pelo Asset Browser; não fixe URL de servidor
   Nucleus/cloud. Confirme o caminho disponível nessa instalação. Adicione
   chão colidível, iluminação e obstáculos; fixe unidades em metros.
4. Siga o tutorial oficial de [navegação ROS 2](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/ros2_tutorials/tutorial_ros2_navigation.html)
   e o [índice ROS 2](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/ros2_tutorials/ros2_landing_page.html).
   A referência é diferencial apenas neste perfil: no OmniGraph use os DOFs,
   raio e separação de rodas do asset real. Use os parâmetros geométricos do asset selecionado.
5. Configure o grafo de clock, odometria e TF. O TF raiz navegável deve ser
   `odom -> base_link`, e o sensor deve ter TF físico até `base_link`.
   Não renomeie `chassis_link` como base_link sem conferir origem/eixos. Se
   necessário, publique uma transformação fixa correspondente ao modelo.
6. Configure um RTX LiDAR e publicação **LaserScan 2D** em `/scan`, mínimo 5 Hz,
   alcance de referência 12 m (6 m para `carter_short_range`). Verifique o plano
   de varredura e que ele intercepte os obstáculos de interesse. Configure
   `/odom` em >=20 Hz, `nav_msgs/Odometry`, frames `odom`/`base_link`. Não publique
   ground truth no frame `map` nem TF `map -> odom`: pertence ao SLAM/AMCL.
7. Inscreva `/cmd_vel` como **geometry_msgs/Twist**, traduzindo velocidade para
   a articulação usando o controlador diferencial do exemplo oficial.
   Configure watchdog de comandos no controle do simulador antes de qualquer
   ensaio que possa continuar após perda de DDS. O watchdog não está implementado
   neste repositório: não confunda cancelamento de missão com esse mecanismo.
8. Todas as mensagens e TF devem usar tempo de simulação. Publique `/clock`
   enquanto Play está ativo. Configure QoS compatível com os contratos da arquitetura.
9. Salve a cena configurada em caminho local USD, mantendo assets externos
   resolvíveis. Registre caminho, versões e alterações feitas no grafo.
   Não exporte um Occupancy Map da geometria como substituto do SLAM.

Para abrir uma cena já preparada, com o Python fornecido pelo Isaac:

```bash
export ROS_DOMAIN_ID=42
/path/to/isaac-sim/python.sh /path/to/delivery-robot/scripts/run_isaac.py \
  --stage /absolute/path/factory.usd --headless
```

O runner apenas abre o stage, habilita o bridge e dá Play; ele não monta os
sensores nem cria o grafo por inferência. Também é possível executar pela GUI.
Se a aplicação exigir EULA/conta/downloads, configure-os pelos mecanismos NVIDIA.

## Verificar comunicação e movimento

No terminal ROS com workspace sourced:

```bash
ros2 topic info /scan -v
ros2 topic info /cmd_vel -v
ros2 run robot_fabric_sim check_bridge
# Durante uma translação supervisionada em espaço livre:
ros2 run robot_fabric_sim check_bridge --ros-args -p require_motion:=true
```

O checker exige clock avançando, amostras scan/odom, retornos finitos coerentes,
quaternion de odometria válido, stamps alinhados e TF nos stamps dos sensores.
Com `require_motion`, exige deslocamento >5 cm observado por odometria. Isso
não prova física correta por si só: confira também deslocamento do asset na
cena, colisões, escala e ausência de teleport. O checker não movimenta o robô.

Durante operação, acrescente `-p require_map:=true` para validar `map -> odom`.
Inspecione TF também com `ros2 run tf2_ros tf2_echo odom base_link`. Apenas um
processo deve publicar cada aresta. Compare a pose estimada com a visualização;
ground truth pode servir à avaliação, nunca substituir a localização operacional.

## Ensaios pendentes

- Teleop por ROS causando movimento físico, parada e odometria coerentes.
- Mapeamento por scans de corredor fechado, salvamento e retorno do grafo.
- AMCL no mapa salvo e metas Nav2 sem teleop concorrente.
- Obstáculo novo durante uma meta, desvio/replanejamento e recuperação limitada.
- Coleta, confirmação, transporte e confirmação final entre estações reais do mapa.
- Repetição com alcance 6 m, sem modificar missão, medindo impacto em navegação.

Registre rosbag de clock/scan/odom/TF, mapa, posegraph, feedback/resultados,
parâmetros resolvidos e logs para documentar os resultados dos ensaios.
