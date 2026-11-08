# Versões e evidência de compatibilidade

Baseline escolhida: ROS 2 Jazzy, Ubuntu 24.04 nos processos ROS, Nav2 Jazzy,
SLAM Toolbox Jazzy e Isaac Sim 5.1.0 em instalação separada com GPU compatível.
Não compartilhe o Python interno do Isaac com o venv/processos rclpy.

Fontes oficiais consultadas antes da implementação:

- [Isaac Sim v5.1.0 README](https://github.com/isaac-sim/IsaacSim/blob/v5.1.0/README.md).
- [ROS 2 Bridge v5.1.0 CHANGELOG](https://github.com/isaac-sim/IsaacSim/blob/v5.1.0/source/extensions/isaacsim.ros2.bridge/docs/CHANGELOG.md):
  declara adição de Jazzy e atualização das bibliotecas internas Humble/Jazzy.
- [Workspaces oficiais NVIDIA](https://github.com/isaac-sim/IsaacSim-ros_workspaces):
  contém `jazzy_ws` e `humble_ws`.
- [Nav2 branch Jazzy](https://github.com/ros-navigation/navigation2/tree/jazzy):
  parâmetros e bringup usados como base; não copiamos o arquivo inteiro para o projeto.
- [SLAM Toolbox Jazzy launch oficial](https://github.com/SteveMacenski/slam_toolbox/blob/jazzy/launch/online_async_launch.py):
  composição inclui a transição de lifecycle oferecida pelo pacote.
- [ROS Jazzy Ubuntu debs](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html),
  [Nav2](https://docs.nav2.org/getting_started/index.html),
  [SLAM Toolbox](https://docs.ros.org/en/jazzy/p/slam_toolbox/),
  [Isaac instalação ROS](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/install_ros.html).

As páginas HTML foram bloqueadas pelo proxy neste ambiente; as fontes oficiais
GitHub acima foram lidas via raw.githubusercontent.com. Compatibilidade declarada
não é validação end-to-end. Isaac 5.1 foi escolhido como baseline explícita,
não como afirmação de versão mais recente. O README do Isaac v5.1 recomenda
Ubuntu 22.04 para build do simulador e ressalva build em 24.04 com GCC 11;
isso não muda o alvo Ubuntu 24.04 do contêiner ROS separado.

## Recursos do simulador

O README oficial v5.1 lista RTX 4080 como mínimo de workstation e A40 para
datacenter, além de driver NVIDIA adequado e Internet para assets/extensões.
Use o [Compatibility Checker e requisitos completos da NVIDIA](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/requirements.html)
antes de escolher a máquina; GPU com CUDA apenas não garante suporte RTX.
Memória RAM, VRAM e disco exigidos dependem da cena e dos sensores; reserve,
como orçamento inicial de desenvolvimento (não mínimo oficial), 64 GB de RAM,
16 GB ou mais de VRAM e 100 GB livres, e meça o cenário escolhido.
Registre versão/driver/GPU/RAM/FPS e taxas dos sensores na primeira validação.

A nuvem atual não expõe `/dev/nvidia*` nem runtime NVIDIA no Docker. Portanto
executar Isaac localmente aqui não foi validado. Uma estação externa com Isaac
pode servir o mesmo domínio DDS; não é necessário migrar missões para essa estação.
