# Primeiros testes de validação

Comece no [Isaac Sim com o iw_hub](isaac_sim.md). Passe à bancada e à pista isolada após preparar o driver, a parada independente, a montagem do LiDAR e a calibração da odometria. Defina antes de cada ensaio os limites de erro final, distância mínima, tempo de imobilização e distância de parada que a equipe aceita para aquela carga, velocidade e condição de piso.

Com a base parada e um alvo visível pelo LiDAR, use `./scripts/robot.sh check PERFIL.yaml mapping` para verificar scan, odometria, relógio e TF. Troque `mapping` por `operation` após a inicialização do AMCL para verificar também `map → odom`. O diagnóstico apenas observa o grafo.

Grave os tópicos em um terminal no mesmo domínio com `./scripts/robot.sh record registros/ensaio-01`. Guarde o bag, o log do bringup, o commit, o YAML da plataforma, a revisão do firmware, o mapa, a carga e as estações escolhidas. Registre o instante da ação ou falha simulada e o que aconteceu depois.

| Ensaio | Procedimento | Critério observável |
| --- | --- | --- |
| I1 · Mapeamento autônomo | No Isaac, aguardar o mapa inicial, habilitar com `e` e iniciar com `a`. Repetir para testar `p`, aguardar o cancelamento e assumir com `m`. Salvar a revisão com `v`. | Nav2 recebe metas sucessivas em piso conhecido e o SLAM amplia a área mapeada. Ao parar, o robô cancela a meta e fica disponível para o teclado. A exportação gera YAML e imagem para operação. Para validar a retomada do SLAM, confirme também a geração de `.posegraph` e `.data`. |
| I2 · Entrega nominal | Executar uma entrega entre duas estações. | O robô chega às duas poses. Sai da coleta depois de `c` e só conclui depois de `r`. |
| I3 · Alternativa de rota | Introduzir barreira por meio seguro em um corredor simulado com outra passagem. | Os caminhos antes e depois diferem. O robô segue por uma passagem livre sem contato. |
| I4 · Bloqueio e cancelamento | Bloquear toda a passagem em simulação e repetir o cenário usando `x` durante o trajeto. | O console informa falha ou cancelamento. A velocidade final retorna a zero e o pedido permanece sem confirmação de entrega. |
| I5 · Sinais interrompidos | Com o Isaac em movimento, pausar a simulação. Repetir em teste controlado com perda isolada de LiDAR ou odometria. | O comando final retorna a zero. A navegação é cancelada. A volta dos dados exige nova habilitação do operador. |
| I6 · Persistência | Reiniciar com o mesmo mapa e em seguida abrir outra revisão. | O mesmo mapa mantém o cadastro. A outra revisão abre um catálogo próprio. |
| B1 · Bancada | Verificar direção das rodas, sinais, TF e operador com os atuadores inibidos conforme o fabricante. Testar o watchdog e a parada independente conforme o procedimento da base. | A base parte bloqueada. Medições do watchdog e da parada satisfazem os critérios registrados. |
| P1 · Pista isolada | Repetir a entrega nominal, o desvio e a interrupção de sinais em condições de teste controladas. | Erro de chegada, distância mínima e parada medidos por referência externa ficam dentro dos limites estabelecidos. |

## Repetir a barreira no Isaac

Use a barreira do [cenário Isaac](isaac_sim.md). Faça um ensaio nominal e uma nova rodada com a barreira na passagem. Registre a hora do estímulo, os planos em `/plan`, a velocidade final em `/cmd_vel` e a trajetória do simulador. Compare os caminhos e confira se existe passagem alternativa dentro do espaço percebido.

## Ensaio adicional no Gazebo

Cadastre uma estação a oeste da faixa entre as estantes e outra a leste. Faça primeiro a viagem nominal. Em uma nova rodada, inicie a entrega e insira a barreira antes de a base entrar na faixa central. Copie o valor de `GZ_PARTITION` registrado no log da sessão e execute `./scripts/robot.sh obstacle detour PARTICAO` em outro terminal. Para fechar toda a passagem, reinicie a sessão de operação e repita com `obstacle closed`. Cada reinício recarrega o cenário sem a barreira. Use o RViz para verificar o caminho seguido e guarde os planos do tópico `/plan`.

O resultado da action e a pose do AMCL ajudam a investigar falhas. Para avaliar a precisão física, registre o erro com uma referência externa à estimativa do robô. Repita as rodadas e reporte quantas passaram em cada condição, junto das falhas observadas.

Os primeiros ensaios físicos cobrem uma pista isolada. A circulação em produção exige análise da instalação e verificação das proteções aplicáveis. [ISO 3691-4:2023](https://www.iso.org/standard/83545.html)
