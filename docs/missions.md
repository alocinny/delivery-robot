# Operação e estações

Use o console aberto pela sessão ou execute `./scripts/robot.sh operator` em um terminal no mesmo domínio ROS. A sessão atende um operador.

| Tecla | Ação |
| --- | --- |
| `s` | Consulta o estado da base e mostra o primeiro pré-requisito indisponível. |
| `e` e `b` | Solicitam habilitação ou bloqueio de movimento pelo software. |
| `a` | Inicia uma rodada autônoma de exploração durante o mapeamento. Requer primeiro mapa e movimento habilitado. |
| `p` | Interrompe a exploração e solicita o cancelamento da meta ativa. |
| `m` | Solicita o fim da exploração e abre o teclado. A teleoperação assume após o término confirmado da meta. Ctrl+C volta ao menu. |
| `v` | Salva a grade de ocupação e tenta exportar o grafo do SLAM em um prefixo novo. |
| `l` | Mostra os números, nomes e posições das estações. |
| `g` | Grava a pose atual da base parada como estação. |
| `d` | Seleciona a origem e o destino por número e pede confirmação. |
| `c` e `r` | Confirmam colocação da carga ou retirada na etapa correspondente. |
| `x` | Solicita cancelamento e aguarda o resultado. |
| `q` | Encerra o console e solicita bloqueio de movimento. |

## Cadastro

As estações são cadastradas no modo `operation`, com um mapa salvo. No modo `mapping`, use `v` para salvar em um prefixo como `maps/fabrica/map` e `q` para sair. O arquivo a carregar na operação será `maps/fabrica/map.yaml`. O YAML e o PGM precisam ficar juntos. Os arquivos `.posegraph` e `.data` permitem retomar o mapeamento. Se houver um aviso apenas sobre o grafo, o mapa de ocupação continua disponível para operação. [Comandos de operação no Windows](isaac_sim.md)

Carregue o mapa e indique no RViz a pose inicial aproximada. Antes de habilitar, confira o alinhamento do LiDAR com o mapa. Posicione a base no ponto de parada, com a orientação da estação. Durante o cadastro simulado, use **2D Goal Pose** para deslocamentos supervisionados. Na base física, use o modo de posicionamento do fabricante ou uma meta supervisionada com a cadeia de movimento ativa. Use metas diretas no RViz durante o comissionamento, antes de executar entregas.

Com a base parada e localizada, use `g`. Use nomes de até 64 caracteres com letras ASCII, números, hífen ou sublinhado. Exemplos incluem `Recebimento` e `Montagem_1`. Após o cadastro, use `l` e confira as posições.

O arquivo de estações fica ao lado do mapa. Seu nome depende do conteúdo do YAML e da imagem. Uma nova revisão abre outro cadastro, para que o operador confira as poses nesse mapa. Guarde mapa e cadastro juntos com os registros do ensaio.

## Entrega

Escolha duas estações com `d`. Quando o robô chegar à origem, coloque a peça e confirme com `c`. No destino, retire a peça e confirme com `r`. Se houver falha durante o transporte, confira onde pararam o robô e a carga antes de fazer outro pedido. O console mostra no terminal as transições e o resultado da action.

Clientes ROS podem consultar `/stations/list`, cadastrar por `/stations/register` e solicitar uma entrega por `/deliver`. O cliente existente `scripts/deliver.py` aceita diretamente os nomes das estações com o ambiente ROS carregado.
