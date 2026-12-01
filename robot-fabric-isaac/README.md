# Robot Fabric — MVP de entregas no Isaac Sim

O responsável pelo levantamento descobre estações com a câmera do iw_hub, escolhe a área em que o robô deve parar e lhe dá um nome. Depois, o operador solicita entregas entre essas áreas na mesma sessão. Cada levantamento começa com um mapa e um cadastro vazios.

## Iniciar no Windows

Na raiz do projeto, com o ambiente Isaac Sim e ROS 2 Jazzy/Pixi desta máquina:

~~~powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File ".\run-mvp.ps1" -Mapa Empilhadeiras -TestarBloqueio
~~~

Também aceita Industrial, Original, um caminho local entre aspas ou uma URL HTTPS para um USD. O USD deve ser um ambiente com piso horizontal em metros, eixo Z para cima, colisores, referências resolvíveis e espaço livre na posição inicial do iw_hub. O robô leva sua própria câmera e LiDAR. Os códigos de piso esperados pela câmera vertical são ArUco DICT_4X4_50, com lado preto de 0,84 m e margem branca. Em ambientes sem sinalização, o responsável pode instalar as placas durante o levantamento.

## Levantamento e cadastro

1. Observe o mapa do SLAM no RViz. Digite **automatico** para visitar fronteiras acessíveis. Outro comando interrompe a exploração ao final do trecho atual. **explorar** percorre um único trecho. **girar** faz uma varredura visual no lugar. Para dirigir o levantamento, use a ferramenta **Publish Point** do RViz, clique no piso livre e digite **ir clique**.
2. Se o cenário já tem placas, passe perto delas. Em um galpão sem placas, pare ao lado da área escolhida e digite, por exemplo, **instalar 7**. O simulador coloca uma placa no piso 1,5 m à frente do robô. Esse comando só altera a cena da sessão. Aguarde a mensagem de detecção ou consulte **listar**.
3. Com **Publish Point**, indique o centro da área livre de parada e digite **cadastrar 7 clique Recebimento**. Para usar o local onde o robô está parado, use **cadastrar 7 aqui Recebimento**. A área tem raio de 45 cm e deve ficar a até 3 m da placa observada. Nome e ID são únicos na sessão.
4. Repita em outro setor com outro ID e nome. Digite **finalizar** quando o mapa cobrir os percursos de interesse. O sistema grava o mapa de ocupação e os cadastros na pasta de execução indicada no terminal e libera o despacho.

## Solicitar uma entrega

Se os nomes cadastrados forem Recebimento e Montagem, digite **entregar Recebimento > Montagem** no terminal interativo do MVP. O robô vai até a origem. Após colocar a carga, digite **carregado**. No destino, retire-a e digite **recebido**. Essas confirmações são manuais. O sistema volta a aceitar solicitações. **listar** mostra as áreas. **sair** encerra a sessão.

Com **-TestarBloqueio**, a primeira rota de transporte com mais de aproximadamente 4 m recebe uma barreira transversal após a coleta. A barreira é removida ao final da solicitação. O planejador consulta a ocupação e as leituras atuais do LiDAR a cada trecho. É necessário haver outro caminho livre para completar o desvio. Sem a opção, o robô continua reagindo aos obstáculos observados.

## Componentes e evidências

- **runtime/scene.py** carrega o ambiente, configura os sensores do robô e renderiza a câmera embarcada. O detector lê pixels. A pose USD do robô é usada no simulador para a câmera de gravação, instrumentação e posicionamento de objetos do ensaio.
- **runtime/wheel_odometry.py** integra velocidades medidas nas juntas do acionamento diferencial e publica odometria e TF. A calibração de raio e bitola vem do modelo do robô.
- **ros2_ws/src/factory_bringup** inicia o SLAM Toolbox, que recebe o LiDAR frontal e a transformação da base.
- **ros2_ws/src/factory_missions/navigation.py** transforma as observações visuais para o referencial map e calcula rotas A* no mapa do SLAM, com inflação de obstáculos e leituras locais do laser.
- **ros2_ws/src/factory_missions/mission_manager.py** coordena levantamento, cadastro e despacho. Reutiliza as classes Mission, Station e StationStore da arquitetura Robot Fabric, em core.py, sob a licença Apache 2.0 incluída na pasta.
- **runs/** contém uma pasta por sessão. map.yaml e map.pgm representam a ocupação no momento da aprovação. areas.json vincula IDs observados, nomes e centros escolhidos. stations.json armazena as estações no formato Robot Fabric. Os arquivos aruco-*.png mostram os códigos efetivamente vistos. mission.log registra as etapas e as confirmações.
- Esta versão opera e aceita entregas consecutivas com o SLAM da sessão ativo. Reiniciar o programa começa um novo levantamento. A entrada histórica run-demo.ps1 continua disponível para reproduzir ensaios anteriores.
