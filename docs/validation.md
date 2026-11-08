# Testes e validação

## Testes automatizados

Com Docker instalado, execute na raiz do repositório:

```bash
./scripts/container.sh
# Dentro do contêiner:
./scripts/build_and_test.sh
```

O script compila os pacotes, verifica a importação das interfaces geradas e
executa a suíte pytest em `tests/`. Os testes próprios são executados diretamente
pelo pytest; não há suítes registradas no `colcon test`.

A suíte cobre lógica de entregas, persistência e validação de estações, perfis
herdados, exclusão de metas concorrentes, rejeição e aborto de navegação,
cancelamento, timeouts e bloqueio de novas missões quando o estado remoto é incerto.

Os testes de integração ROS usam um servidor substituto para a action
`NavigateToPose`. Eles exercitam actions, serviços, tipos gerados e executor ROS,
mas não executam o planejador, o controlador Nav2 ou a física do simulador.

### Testes de contratos sem o runtime completo

Para executar os testes usando a imagem de desenvolvimento Nav2 e os contratos
oficiais fixados por commit:

```bash
export ROBOT_FABRIC_DEPS="$HOME/.cache/robot-fabric/dependencies"
./scripts/test_contracts_container.sh
```

O helper mantém as dependências fora do repositório e compila `nav2_common`,
`nav2_msgs` e os pacotes próprios. `BUILD_TESTING=OFF` aplica-se aos alvos CMake;
os testes próprios continuam sendo executados pelo pytest. Esse procedimento
não instala SLAM nem verifica a inicialização do runtime completo Nav2.

## Validação no simulador

A validação integrada no Isaac Sim permanece pendente. Os testes automatizados
não comprovam movimento, qualidade do mapa ou desempenho de navegação.

| Área | Critério de aceitação |
| --- | --- |
| Bridge e plataforma | Clock, TF e sensores coerentes; comandos ROS produzem movimento e parada observáveis |
| SLAM e persistência | Mapa obtido por LaserScan; ocupação e posegraph salvos e restaurados |
| AMCL e Nav2 | Relocalização, metas com diferentes orientações e desvio de obstáculos |
| Entregas | Coleta e entrega entre estações estimadas no mapa, com confirmações e cancelamento |
| Perfis de sensores | Repetição do cenário com LiDAR de 6 m usando o mesmo gerenciador de missões |

### Procedimento

1. Registre GPU, driver, versões, cena, parâmetros e taxas dos sensores. Execute
   o diagnóstico descrito em [Isaac Sim](isaac_sim.md).
2. Conduza o robô e obtenha o mapa a partir dos scans. Salve os arquivos `.yaml`,
   `.pgm`, `.posegraph` e `.data`; verifique sua restauração.
3. Relocalize com AMCL e execute metas de diferentes orientações. Insira um
   obstáculo e verifique desvio ou replanejamento. Um cenário bloqueado deve
   terminar com falha limitada, sem colisão ou recuperações indefinidas.
4. Cadastre duas poses estimadas e execute o fluxo de entrega. Cancele uma
   missão em trânsito e confirme o término da navegação e a imobilidade do robô.
5. Repita o cenário com o perfil de LiDAR de 6 m e registre diferenças de
   desempenho e limitações.

Mantenha rosbag, parâmetros resolvidos, artefatos de mapa e logs associados aos
resultados. Avalie a localização estimada contra ground truth apenas como métrica;
a pose operacional deve continuar sendo produzida pelo sistema de localização.
