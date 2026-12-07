# Delivery Robot

Quando um setor precisa de uma peça que está em outro, alguém tem de parar o que está fazendo para buscá-la. O Delivery Robot assume esse trajeto em um galpão simulado no Isaac Sim. O iw_hub mapeia os corredores com o LiDAR, a câmera ajuda a identificar as estações e o operador pede a entrega pelo nome de cada setor.

## Nós do MVP

```mermaid
flowchart LR
    Isaac["Isaac Sim · iw_hub e ROS 2 Bridge"]
    Odom["wheel_odometry"]
    Slam["slam_toolbox"]
    Frames["chassis_lidar_front"]
    Nav["factory_navigation"]
    Rviz["rviz2"]

    Isaac -->|/wheel_states| Odom
    Isaac -->|/scan_front e /clock| Slam
    Isaac -->|/scan_front| Nav
    Odom -->|/tf| Slam
    Odom -->|/odom e /tf| Nav
    Frames -->|/tf_static| Slam
    Frames -->|/tf_static| Nav
    Slam -->|/map e /tf| Nav
    Slam -->|/map| Rviz
    Rviz -->|/clicked_point| Nav
    Nav -->|/plan e /trail| Rviz
    Nav -->|/cmd_vel| Isaac
```

O nó `factory_navigation` roda no mesmo processo que lê os comandos do operador. Ele recebe o mapa do SLAM Toolbox, consulta as leituras do LiDAR e envia as velocidades para o iw_hub. O RViz mostra o mapa e o trajeto e permite escolher pontos com **Publish Point**.

## Como executar

No Windows, o launcher usa o Pixi em `%LOCALAPPDATA%\pixi\bin\pixi.exe` e o manifesto ROS 2 Jazzy em `C:\IsaacSim-ros_workspaces\jazzy_ws\pixi.toml`. O ambiente Pixi deve definir `isaac_sim_package_path` com o caminho do Isaac Sim. O galpão de empilhadeiras vem do catálogo da NVIDIA.

Abra o PowerShell na raiz do repositório e rode o comando abaixo. A opção `-TestarBloqueio` coloca uma barreira durante o transporte para o robô recalcular a rota quando houver outra passagem.

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File ".\run-mvp.ps1" -Mapa Empilhadeiras -TestarBloqueio
```

1. No terminal do MVP, digite `automatico` para começar o levantamento. Acompanhe o mapa no RViz.
2. Passe perto das placas ArUco que identificam os setores. Use **Publish Point** para marcar a área de parada no mapa e digite, por exemplo, `cadastrar 7 clique Recebimento`, usando o ID da placa vista pela câmera.
3. Cadastre pelo menos duas áreas e digite `finalizar`. Se você cadastrou Recebimento e Montagem, digite `entregar Recebimento > Montagem`.
4. Digite `carregado` após colocar a peça na origem e `recebido` após retirá-la no destino. Digite `sair` para encerrar.

O [guia do MVP](robot-fabric-isaac/README.md) detalha o levantamento e a entrega. A [arquitetura dos pacotes ROS 2](docs/architecture.md) descreve o fluxo com Nav2 que fica em `src/`.
