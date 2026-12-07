# Estações e entregas no Robot Fabric

Cada estação tem um nome e uma pose no referencial `map`. No workspace em `src/`, o serviço `/stations/register` grava essa associação e `/stations/list` mostra o cadastro. O arquivo JSON permite usar as mesmas estações após fechar e reabrir o workspace com o mesmo mapa.

O pedido de entrega chega pela action `/deliver` com os nomes da origem e do destino. O gerenciador consulta o cadastro e pede ao Nav2 que leve o robô até a origem. Quando ele chega, quem colocou a peça chama `/delivery/confirm_pickup`. O robô segue para o destino, onde `/delivery/confirm_dropoff` encerra o pedido.

O gerenciador atende uma entrega por vez. Se o operador cancelar enquanto o robô estiver em movimento, o gerenciador encaminha o cancelamento ao Nav2. O script `scripts/deliver.py` é um cliente dessa action e pode ser chamado com os nomes das duas estações.

No [MVP com o iw_hub](../robot-fabric-isaac/README.md#cadastrar-estações-e-pedir-uma-entrega), o operador faz o cadastro e confirma a movimentação da peça pelo terminal da sessão.
