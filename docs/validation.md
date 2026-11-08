# Validação e limitações

Validação local em 8 de novembro de 2026, no checkout GitHub `delivery-robot`,
branch `feat/robot-fabric-ros2`. Repositório inicialmente sem commits/arquivos;
nenhum código CoppeliaSim estava disponível para reaproveitar ou migrar.

## Evidências executadas

| Verificação | Resultado e alcance |
| --- | --- |
| Imagem `ros:jazzy-ros-base-noble` fixada por digest | Download com verificação, execução e ROS Jazzy disponíveis |
| Build colcon dos 6 pacotes próprios | **6 concluídos**, incluindo geração real das interfaces ROS |
| Testes de domínio/configuração na imagem base | **19 passaram**, sem ROS fake para a lógica pura |
| Imagem oficial `ghcr.io/ros-navigation/navigation2:jazzy` fixada por digest | Executada; contém dependências de desenvolvimento, não o runtime completo Nav2 |
| Build de `nav2_common`, `nav2_msgs` oficiais e 6 pacotes próprios | **8 concluídos**; Nav2 fonte no commit `94d1c2a345dda6ff637e6a72c9101d927ee99f19` |
| pytest completo com middleware ROS e interfaces geradas | **30 passaram**, repetidos com sucesso pelo helper salvo, nenhum skipped/xfail; 19 de domínio/configuração e 11 casos ROS |
| Build da imagem completa via apt | **Bloqueado**: proxy retorna 403 para packages.ros.org; nenhuma verificação TLS/assinatura foi desativada |
| Isaac Sim, movimento físico, scans reais, mapa, AMCL e navegação | **Não executados**, sem GPU NVIDIA exposta |

O teste ROS usa **um test double explícito** para a action NavigateToPose.
A comunicação de actions/services, geração de tipos e executor são ROS reais;
não há física, planejador ou controlador Nav2 rodando nesse teste. As poses de
estações nos testes são dados de teste, não resultados do Isaac.

O suite exercita entrega completa com duas confirmações, cadastro e restauração,
validação de poses, snapshot das estações, escrita com falha, perfis herdados,
rotas inválidas, exclusão de metas concorrentes, rejeição/aborto de navegação,
cancelamento durante navegação e espera, timeouts e interlock quando o Nav2
não confirma término. Não adicionamos testes triviais para inflar contagens.

## Reproduzir testes independentes do simulador

```bash
# Na raiz, com Docker e leitura GitHub; usa cache externo de dependências:
./scripts/test_contracts_container.sh
```

Esse fallback baixa uma imagem oficial de desenvolvimento e gera somente os
contratos oficiais Nav2 a partir da fonte pinada. `BUILD_TESTING=OFF` se aplica
aos alvos CMake de geração; todos os 30 testes próprios são executados por pytest.
Ele não instala SLAM nem prova que o Nav2 inteiro inicia. Mantém fontes externas
em `/workspace/dependency-cache` (ou `ROBOT_FABRIC_DEPS`), fora do repositório.
Não registre esse cache como um repositório do projeto.

Com acesso apt, o caminho completo é `./scripts/container.sh` seguido de
`./scripts/build_and_test.sh`. O script exige import das interfaces antes do
pytest para não transformar ausência de ROS em aprovação por skip. `colcon test`
não possui suítes registradas nesses pacotes iniciais; os testes próprios ficam
em `tests/` e são executados explicitamente pelo pytest. Zero testes colcon não
é usado como evidência de prontidão.

## Aceitação incremental

| Etapa | Estado |
| --- | --- |
| 0 — Inspeção e branch | Concluída para GitHub; checkout vazio, histórico novo preservado pelos commits |
| 1 — Workspace e contratos | Build e testes próprios concluídos; runtime completo ainda bloqueado por rede |
| 2 — Plataforma de referência no Isaac | Contrato, perfil, diagnóstico e procedimento preparados; cena/grafo e movimento pendentes |
| 3 — SLAM e persistência | Launch com lifecycle e ferramenta de save preparados; mapa real/retomada não validados |
| 4 — AMCL e Nav2 | Composição e overlays implementados; metas, obstáculos e recuperação não validados no simulador |
| 5 — Entregas | Lógica e integração ROS testadas; entrega física simulada pendente |
| 6 — Modularidade | Dois perfis resolvidos por teste sem alterar missão; segundo ensaio sensorial real pendente |
| 7 — Exploração e expansões | Não implementadas |

## Critérios ainda exigidos no simulador

1. Registrar GPU/driver/versões, cena e taxas; verificar clock, TF, sensor e movimento real.
2. Dirigir por ambiente desconhecido e obter mapa do scan; salvar novos arquivos
   `.yaml`, `.pgm`, `.posegraph`, `.data` e restaurá-los sem usar ocupação ground truth.
3. Relocalizar com AMCL e executar metas de diferentes orientações. Inserir
   obstáculo e observar desvio/replanejamento; cenário bloqueado deve terminar
   com falha limitada, sem colisão e sem loop de recuperações indefinido.
4. Cadastrar duas poses estimadas, executar coleta/entrega lógica e cancelar
   em trânsito. Confirmar término do comando de navegação e imobilidade do asset.
5. Repetir com LiDAR 6 m e os parâmetros correspondentes; missão deve ser o
   mesmo executável e código. Registrar diferenças de desempenho/limitações.

Registre rosbag, parâmetros, artefatos de mapa e logs antes de atribuir PASS.
Não há números de desempenho nem sucesso de simulação inventados.

## Configuração reutilizável da nuvem

Foram salvos no rascunho do ambiente `install_script` (helper de testes ROS
independentes do simulador), `start_skill` (inicialização, verificações e
limitações) e a adição de `packages.ros.org` aos domínios customizados já
existentes da documentação. Salvar o rascunho não executa/aplica/publica essas
alterações. Revise e salve as configurações, depois publique pelo produto.
Após a rede ser aplicada, repita o build completo antes de marcá-lo como pronto.

Os commits criados aqui são locais, sem push. A restauração de commits locais
não foi testada em nova tarefa; mantenha um backup Git ou publique a branch
no GitHub antes de depender dessa restauração. Nenhuma publicação remota foi
feita automaticamente.
