# Estações e entregas

As estações são poses semânticas estimadas em `map`, separadas da ocupação.
Após localizar o robô em uma estação, obtenha a pose estimada com TF ou RViz,
confira a acessibilidade e registre via serviço. Não use ground truth USD como
pose operacional. O serviço aceita poses planares com quaternion normalizado.

```bash
ros2 service call /stations/register robot_fabric_interfaces/srv/RegisterStation \
  "{name: coleta, pose: {header: {frame_id: map}, pose: {position: {x: 1.0, y: 2.0}, orientation: {w: 1.0}}}}"
ros2 service call /stations/register robot_fabric_interfaces/srv/RegisterStation \
  "{name: entrega, pose: {header: {frame_id: map}, pose: {position: {x: 5.0, y: 2.0}, orientation: {w: 1.0}}}}"
ros2 service call /stations/list robot_fabric_interfaces/srv/ListStations '{}'
ros2 action send_goal /deliver robot_fabric_interfaces/action/Deliver \
  '{source: coleta, destination: entrega}' --feedback
```

As coordenadas são exemplos de sintaxe: substitua por poses alcançáveis do seu
mapa. Não são evidência de estações existentes numa fábrica simulada.

Fluxo: `to_pickup → waiting_pickup → to_dropoff → waiting_dropoff → succeeded`.
Ao chegar, confirme logicamente em outro terminal:

```bash
ros2 service call /delivery/confirm_pickup std_srvs/srv/Trigger '{}'
# Depois de waiting_dropoff:
ros2 service call /delivery/confirm_dropoff std_srvs/srv/Trigger '{}'
```

Não há garra, correia ou carga física simulada. Confirmação fora da etapa correta
é recusada. O arquivo JSON é substituído atomicamente antes de anunciar sucesso;
erros de gravação preservam o cadastro em memória. O caminho padrão é
`~/.robot_fabric/stations.json`; use `stations_file:=/ws/.runtime/stations.json`
no launch para escolher outro local. O bringup já usa `.runtime/stations.json`
na pasta de execução, persistindo no volume do workspace em contêineres descartáveis.
Missões em andamento não são restauradas após reinício; não há fila nem autenticação
multiusuário. Ao reiniciar, confira Nav2 antes de enviar outra meta.

## Cancelamento e falhas

Um cliente rclpy pode chamar `ClientGoalHandle.cancel_goal_async()` no handle
retornado por `send_goal_async`. O helper abaixo oferece o mesmo comportamento
por Ctrl+C e aguarda o resultado de cancelamento:

```bash
python3 scripts/deliver.py coleta entrega
```

Estados terminais de erro são `failed` e `canceled`. Origem/destino inválidos,
meta concorrente, Nav2 indisponível e estado remoto incerto são recusados.
Nav2 abortado/rejeitado aborta a missão. Deadlines padrão: navegação 300 s,
confirmação 300 s e resposta/cancelamento 10 s (parâmetros do node).
O timeout não depende de avanço do clock. Se Nav2 não confirmar término,
`uncertain` bloqueia novas entregas: inspecione a navegação e reinicie o servidor.
A action de cancelamento não substitui parada de emergência nem watchdog da base.
