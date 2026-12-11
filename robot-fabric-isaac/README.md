# Entregas com o iw_hub no Isaac Sim

Este roteiro documenta a demonstração acadêmica com o iw_hub. O [guia de validação no Isaac](../docs/isaac_sim.md) usa este cenário com o bringup ROS 2 e o Nav2 por meio da opção `-SomentePlataforma`.

Cada sessão começa com um mapa vazio. O iw_hub percorre o galpão, o LiDAR ajuda a desenhar os corredores e a câmera voltada para o piso lê as placas ArUco. A placa identifica o setor. Quem faz o levantamento escolhe onde o robô deve parar e dá um nome ao local.

## Abrir a simulação

Use o comando do [README principal](../README.md#como-executar) na raiz do repositório ou nesta pasta. Além de `Empilhadeiras`, `-Mapa` aceita `Industrial`, `Original`, o caminho de um USD local ou uma URL HTTPS. O cenário precisa de piso horizontal em metros, eixo Z para cima, colisores e espaço livre para a posição inicial. A opção `-PosicaoInicial "X,Y,Z"` permite indicar outra posição em metros.

## Mapear o galpão

- Digite `automatico` para o robô visitar as bordas das áreas que ainda faltam mapear. Outro comando assume o controle quando o trecho atual termina.
- Use `explorar` para percorrer um trecho ou `girar` para a câmera varrer o entorno. Para mandar o robô a um ponto específico, marque o local com **Publish Point** no RViz e digite `ir clique`.
- Se o cenário vier sem placas, pare perto do setor e digite, por exemplo, `instalar 7`. A simulação coloca a placa no piso, a 1,5 m à frente do robô. As placas usam ArUco `DICT_4X4_50`, com quadrado preto de 84 cm e margem branca.

## Cadastrar estações e pedir uma entrega

Depois que a câmera enxergar a placa, use **Publish Point** para escolher uma área livre e digite `cadastrar 7 clique Recebimento`. Você também pode usar `cadastrar 7 aqui Recebimento` para registrar a posição atual do robô. A área de parada tem raio de 45 cm e o centro deve ficar a até 3 m da placa. Digite `listar` para consultar os IDs vistos e as áreas cadastradas.

Cadastre dois ou mais setores e digite `finalizar` para salvar o mapa e abrir o despacho. Com Recebimento e Montagem no cadastro, use `entregar Recebimento > Montagem`. O robô vai ao Recebimento e espera o comando `carregado`. Em Montagem, `recebido` encerra a entrega e libera o próximo pedido.

Quando há uma barreira na passagem, a navegação usa o mapa e o LiDAR para procurar outro caminho. O SLAM continua rodando entre as entregas. Digite `sair` para fechar a sessão.

Em `runs/`, a pasta da sessão guarda o mapa de ocupação (`map.yaml` e `map.pgm`), os centros das áreas (`areas.json`), o cadastro (`stations.json`) e as imagens das placas que a câmera leu. As [interfaces do iw_hub](docs/interfaces.md) mostram como esses dados passam entre o simulador e o ROS 2.
