# Ambiente de execução

O fluxo principal usa Ubuntu 24.04, ROS 2 Jazzy, Nav2 e SLAM Toolbox da mesma distribuição. Use o Python que acompanha o ROS em um terminal sem Conda ativo. Instale o ROS com o [guia do Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html), depois instale as dependências.

```bash
sudo apt update
sudo apt install python3-colcon-common-extensions python3-pytest python3-yaml \
  ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox \
  ros-jazzy-rviz2 ros-jazzy-teleop-twist-keyboard ros-jazzy-rosbag2
```

O Isaac Sim é o ambiente de validação do iw_hub. Configure a instalação e a conexão com o ROS segundo o [guia do Isaac](isaac_sim.md). Para rodar também o galpão opcional do Gazebo, instale `ros-jazzy-ros-gz`. O Gazebo Harmonic carrega a cena local. O modo `headless:=true rviz:=false` exige um ambiente com renderização funcional para o LiDAR. [Instalação do Gazebo para ROS](https://gazebosim.org/docs/harmonic/ros_installation/)

```bash
./scripts/robot.sh build
./scripts/build_and_test.sh
```

O Dockerfile cobre build e testes de contrato ROS em Linux. Use `./scripts/container.sh ./scripts/build_and_test.sh` para executá-los em um container. Os testes de action usam um servidor de teste para reproduzir falhas e cancelamentos controlados. A validação com Nav2, Gazebo e bancada segue os [ensaios próprios](validation.md).

A imagem base do Docker está fixada por digest. As versões dos pacotes apt acompanham a distribuição Jazzy. Registre commit, versões dos pacotes, firmware, perfil e mapa junto às evidências. A [demonstração no Isaac Sim](isaac_sim.md) usa um ambiente Windows com Pixi e o Python da instalação do Isaac.
