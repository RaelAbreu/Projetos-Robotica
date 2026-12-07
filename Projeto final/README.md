# Projeto Final — Planejamento de Tarefas e Navegação Autônoma no Warehouse (ROS 2 Humble)

Solução completa para o **Projeto Final (`warehouse_task_challenge`)** em **ROS 2 Humble** + **Gazebo Classic 11**, combinando:

1. **Behavior Tree de Planejamento de Tarefas (`BehaviorTree.CPP v3`)** — executada em C++ (`warehouse_task_bt/bt_executor`) com árvore declarativa em [`task_planner.xml`](src/robot_control/behavior_trees/task_planner.xml) e monitoramento ao vivo no **Groot / Groot2** via ZMQ.
2. **Planejador Ótimo por Programação Dinâmica + Replanejamento Reativo** — ordena `T1`–`T7` respeitando dependências (`depends_on`) e distância euclidiana mínima, com preempção instantânea ao receber `DYNAMIC_CHANGE` (interdição de `PACK_A`, redirecionamento para `PACK_B` e inclusão de `T6`/`T7`).
3. **Navegação Autônoma com Nav2, AMCL e Desvio Dinâmico por LiDAR 2D** — árvore de navegação customizada ([`navigate_warehouse.xml`](src/robot_control/behavior_trees/navigate_warehouse.xml)) + [`nav_bridge_node.py`](src/robot_control/robot_control/nav_bridge_node.py) com controle dinâmico de `/speed_limit` e modo **"Parar e Observar" (`YIELD`)** para obstáculos móveis (`cart_1`, `cart_2`, `drum_1`).

## Sumário

1. [Estrutura do Workspace](#1-estrutura-do-workspace)
2. [Pré-requisitos e Instalação](#2-pré-requisitos-e-instalação)
3. [Configuração da Prova (`challenge.yaml`)](#3-configuração-da-prova-challengeyaml)
4. [Como Executar](#4-como-executar)
5. [Arquitetura de Controle e Behavior Trees](#5-arquitetura-de-controle-e-behavior-trees)
6. [Papel de Cada Prática na Tarefa Final](#6-papel-de-cada-prática-na-tarefa-final)
7. [Vídeo de uma Execução de Sucesso](#7-vídeo-de-uma-execução-de-sucesso)
8. [Principais Problemas Encontrados](#8-principais-problemas-encontrados)
9. [O Que Pode Ser Melhorado](#9-o-que-pode-ser-melhorado)
10. [Divisão de Trabalho por Integrante](#10-divisão-de-trabalho-por-integrante)

---

## 1. Estrutura do Workspace

| Diretório | Descrição |
|---|---|
| `src/robot_control` | Pacote principal (`ament_python`): `warehouse_planner_node.py` (servidor de skills BT + Programação Dinâmica), `nav_bridge_node.py`, parâmetros Nav2/AMCL, launches, mapa e BTs (`task_planner.xml`, `navigate_warehouse.xml`). |
| `src/warehouse_task_bt` | Pacote C++ (`ament_cmake`): executor `bt_executor` (`BehaviorTree.CPP v3` + `PublisherZMQ`) e interface de serviço `BtStep.srv` (`/warehouse_bt/step`). |
| `src/warehouse_task_challenge` | Pacote oficial do avaliador da Projeto Final(`arena.launch.py`), marcadores visuais, estações e `dynamic_obstacle_manager`. |
| `src/aws-robomaker-small-warehouse-world` | Mundo 3D AWS RoboMaker Small Warehouse (branch `ros2`). |
| `ros_exec.sh` / `env_setup.sh` | Scripts auxiliares para configurar `LC_NUMERIC=C`, `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`, Gazebo paths e workspace. |

---

## 2. Pré-requisitos e Instalação

Certifique-se de ter o **ROS 2 Humble**, **Gazebo Classic 11**, **Nav2**, **CycloneDDS** e **BehaviorTree.CPP v3** instalados:

```bash
sudo apt update
sudo apt install -y \
  ros-humble-navigation2 \
  ros-humble-nav2-bringup \
  ros-humble-behaviortree-cpp-v3 \
  ros-humble-rmw-cyclonedds-cpp \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-gazebo-ros2-control
```

Clone o repositório (incluindo os pacotes `robot_control`, `warehouse_task_bt`, `warehouse_task_challenge` e `aws-robomaker-small-warehouse-world`) e compile o workspace:

```bash
mkdir -p ~/robotica_ws/src
cd ~/robotica_ws/src
git clone --depth 1 --branch ros2 https://github.com/aws-robotics/aws-robomaker-small-warehouse-world.git
git clone git@github.com:davihdsantos/warehouse_task_challenge.git
git clone https://github.com/RaelAbreu/Projetos-Robotica.git
```

```bash
mkdir -p ~/robotica_ws/src
cd ~/robotica_ws/src
git clone --depth 1 --branch ros2 https://github.com/aws-robotics/aws-robomaker-small-warehouse-world.git
git clone git@github.com:davihdsantos/warehouse_task_challenge.git

cd ~/robotica_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build
source install/setup.bash
```

---

## 3. Configuração da Prova (`challenge.yaml`)

Seguindo as especificações do desafio, os parâmetros iniciais devem ser definidos em `src/warehouse_task_challenge/config/challenge.yaml` antes da execução (sem sobrescrever via linha de comando no `arena.launch.py`):

```yaml
challenge:
  robot_name: "my_robot"
  arrival_tolerance: 0.65
  max_time_sec: 600.0
  verbose: true
  color_logs: true
  visual_debug: true
  require_plan_submission: true

simulation:
  headless: false
  start_rviz: false
  mapping_mode: false

mission:
  randomize: false
  random_seed: -1
  position_jitter_m: 0.25

dynamic_obstacles:
  enabled: true

dynamic_event:
  enabled: true
  delay_sec: 45.0
```

Perfis recomendados:
- **Mapeamento:** `simulation.mapping_mode: true` e `mission.randomize: false`.
- **Teste padrão (30 pontos):** `simulation.mapping_mode: false`, `mission.randomize: false`, `dynamic_obstacles.enabled: true`, `dynamic_event.enabled: true`.
- **Avaliação com cenário sorteado:** `simulation.mapping_mode: false` e `mission.randomize: true`.

---

## 4. Como Executar

Antes de iniciar uma nova rodada (especialmente após encerrar terminais com `Ctrl+C`), limpe eventuais processos residuais do Gazebo/ROS 2. Isso é importante neste projeto: com processos órfãos, o consumo de CPU se acumula e a simulação passa a travar (ver [seção 8](#8-principais-problemas-encontrados)).

```bash
pkill -9 -f '[g]zserver'; pkill -9 -f '[g]zclient'; pkill -9 -f '[w]arehouse_planner'; pkill -9 -f '[b]t_executor'; pkill -9 -f '[c]hallenge04'; pkill -9 -f '[n]av_bridge'
```

### Terminal 1 — Arena (Gazebo + Avaliador + Obstáculos Móveis)
```bash
cd ~/robotica_ws
source install/setup.bash
./ros_exec.sh ros2 launch warehouse_task_challenge arena.launch.py
```

### Terminal 2 — Solução Autônoma (Nav2 + `nav_bridge` + Behavior Tree)
*(Aguarde o Gazebo abrir completamente antes de iniciar o Terminal 2.)*
```bash
cd ~/robotica_ws
source install/setup.bash
./ros_exec.sh ros2 launch robot_control warehouse_solution.launch.py
```

Argumentos opcionais do `warehouse_solution.launch.py`:
- `rviz:=true` — abre o RViz2 para visualizar mapa, costmaps e trajetória.
- `groot:=false` — desativa o servidor ZMQ do Groot para economizar CPU.
- `auto_start:=false` — aguarda chamada manual a `/challenge04/start`.
- `params_file:=<caminho>` — permite alternar entre configurações do Nav2 (útil para testes A/B).

### Terminal 3 (Opcional) — Monitoramento

Acompanhar eventos e pontuação final:
```bash
cd ~/robotica_ws
source install/setup.bash
./ros_exec.sh ros2 topic echo /challenge04/events
./ros_exec.sh ros2 topic echo /challenge04/score
```

---

## 5. Arquitetura de Controle e Behavior Trees

### 5.1. Behavior Tree de Tarefas (`task_planner.xml`)
Executada pelo nó C++ `bt_executor` a `8.0 Hz`, comunicando-se com o nó Python `warehouse_planner` via `/warehouse_bt/step` (`warehouse_task_bt/srv/BtStep`):

- **`MissionSupervisor` (`ReactiveFallback`)**:
  - `HandleRestart`: se `/warehouse_planner/restart_mission` for acionado, interrompe a execução atual, retorna o robô ao `HOME` (`/gazebo/set_entity_state`), republica `/initialpose` para o AMCL e chama `/challenge04/reset`.
  - `StartupAndRun`: aguarda `/challenge04/mission`, TF `map -> chassis` e servidor `/navigate_to_pose` prontos (`WaitMissionAndNav`), solicita `/challenge04/start` (`StartChallenge`) e entra no `ExecutionLoop`.
- **`ExecutionLoop` (`ReactiveFallback`)**:
  - `IsChallengeFinished`: encerra com sucesso quando o avaliador publica `finished: true`.
  - `HandleDynamicEvent` (`ReactiveSequence`): monitora `IsPlanUpToDate`. Quando o plano inicial precisa ser submetido ou quando o evento `DYNAMIC_CHANGE` (45 s) altera `/challenge04/mission`, interrompe imediatamente (`halt`) qualquer navegação em andamento, recalcula a rota ótima por Programação Dinâmica via `FetchAndSubmitPlan`, aguarda `PLAN_ACCEPTED` e só então envia `replan_ack` em `ConfirmReplanIfDynamic`. Nunca envia `navigate` para estações bloqueadas.
  - `ExecuteNextTask`: seleciona a próxima tarefa liberada (`SelectNextTask`), verifica se o robô já está dentro da tolerância da estação (`IsAlreadyAtStation`) ou navega via Nav2 (`RequestStationNav` → `NavigateToStation` com até 5 retentativas → `WaitEvaluatorArrived`), concluindo a tarefa com `CompleteCurrentTask`.

A tarefa só é considerada concluída quando o **avaliador** publica `ARRIVED`/`TASK_COMPLETED` (pose verdadeira), e não quando o Nav2 retorna sucesso. Isso absorve o erro residual do AMCL.

Para monitorar a árvore ao vivo no **Groot / Groot2**, conecte no host `localhost` usando as portas padrão **`1666`** (Publisher) e **`1667`** (Server) com `groot:=true`.

### 5.2. Navegação (`navigate_warehouse.xml`) e Segurança Dinâmica (`nav_bridge_node.py`)
- **BT de Navegação (`navigate_warehouse.xml`):** replanejamento global contínuo a `2.5 Hz` (`NavfnPlanner` com A*) e seguimento local via `DWBLocalPlanner`, com recuperações (`ClearEntireCostmap`, `Spin`, `Wait`, `BackUp`).
- **Mapa e localização:** mapa estático `maps/warehouse_map.yaml` (274 × 413 células a `0.05 m`), localização por **AMCL** (`likelihood_field`, 500–2000 partículas, `update_min_d = 0.10 m`) e `map -> odom` publicado exclusivamente pelo AMCL.
- **Velocidade Dinâmica (`/speed_limit`):** ajusta continuamente a velocidade máxima entre `0.48 m/s` e `1.20 m/s` conforme a distância livre frontal no `/lidar/scan`.
- **Parar e Observar (`YIELD`):** compara nuvens de pontos do `/lidar/scan` em odom usando o timestamp de simulação (`msg.header.stamp`) para detectar obstáculos móveis à frente (`<= 1.35 m`), parando para aguardar a passagem (`0.8 s`–`2.5 s`) e executando um recuo defensivo curto (`-0.22 m/s`) caso o obstáculo avance abaixo de `0.45 m`.
- **Para-bumper:** obstáculo a menos de `0.24 m` no setor frontal de ±22° zera o comando linear.

---

## 6. Papel de Cada Prática na Tarefa Final

| Prática | O que foi desenvolvido | Como aparece no projeto final |
|---|---|---|
| **01 — ROS 2 e Gazebo** | Ambiente ROS 2 Humble + Gazebo Classic, pacote `model_description`, launch que carrega o robô no mundo, organização do workspace e do repositório. | `src/model_description`, `robot_control/launch/arena_bringup.launch.py`, `robot_control/urdf/my_robot.urdf.xacro`, mundo AWS e a base de TF do robô usada por todo o Nav2. |
| **02 — Controle de velocidade** | Conversão do modelo para URDF, `gazebo_ros2_control` + `diff_drive_controller`, calibração de raio das rodas, distância entre rodas, atrito/inércia e teleoperação. | `config/my_robot_controllers.yaml` (`wheel_separation: 0.26`, `wheel_radius: 0.10`), `/diff_drive_controller/cmd_vel_unstamped` e o `/cmd_vel` que o `nav_bridge` encaminha. Sem essa etapa o Nav2 não teria atuador confiável. |
| **03 — Controle de trajetória** | Nó de controle de pose com PID, seguimento de waypoints por YAML, trajetória em 8 e feedforward. | `pose_controller_node.py`, `mission_follower_node.py`, `trajectory_follower_node.py`, `config/pose_controller.yaml`, `config/trajectory.yaml`, `launch/pose_control.launch.py` e `launch/trajectory.launch.py`. É a base de controle de movimento e a referência usada para validar o comportamento do robô antes de entregar o seguimento ao Nav2. |
| **04 — Sensores** | IMU, GPS com conversão para XYZ, câmera RGB e LiDAR 2D com modelos de ruído, árvore de TF e visualização (RViz/PlotJuggler). | `urdf/sensors.xacro` (noise scales), `config/sensors.yaml`, `gps_to_xyz_node.py`, `imu_noise_node.py`, `wheel_odom_noise_node.py`. O `/lidar/scan` é consumido pelo AMCL, pelo costmap e pela camada reativa `nav_bridge`. |
| **05.1 — Estimação de estados** | Filtro de Kalman do `robot_localization`, `/odometry/filtered`, comparação entre ground truth, medição bruta e estado estimado. | `config/ekf.yaml`, `launch/sim.launch.py` (`ekf:=true`), `slam_odom_node.py`, `slam_eval_node.py` e o `/ground_truth/odom` do plugin `libgazebo_ros_p3d.so`. É a base de instrumentação usada para medir erro de localização. |
| **05.2 — SLAM** | Ruído no LiDAR 2D, configuração do `slam_toolbox`, comparação dos cenários de ruído e teste do robô sequestrado. | `config/slam_toolbox.yaml`, `launch/slam.launch.py`, `maps/warehouse_map.pgm`/`.yaml` e `slam_eval_node.py`.|


---

## 7. Vídeo de uma Execução de Sucesso

Nos testes automatizados com o avaliador oficial (`dynamic_event.enabled: true`, `delay_sec: 45.0`, obstáculos móveis ativos e `require_plan_submission: true`), a solução obteve resultados consistentes entre **29.54 e 29.70 / 30.0**:

| Critério | Pontuação Obtida | Máximo |
|---|---:|---:|
| Planejamento e dependências | 8.0 | 8.0 |
| Eficiência da sequência (`route_efficiency_ratio: 1.0`) | 5.0 | 5.0 |
| Execução das operações (`T1`–`T7`) | 8.0 | 8.0 |
| Replanejamento dinâmico (`PACK_A` bloqueada + `T6`/`T7`) | 6.0 | 6.0 |
| Eficiência temporal | 2.69| 3.0 |
| **Total** | **29.69** | **30.0** |

- **Vídeo da execução de sucesso e pontuação:** (https://drive.google.com/file/d/1Wf6ylOACoIAT5hywvrOyXUU5bnZfBDrT/view?usp=sharing)

---

## 8. Principais Problemas Encontrados

### 8.1. Configuração do Nav2

O ajuste do Nav2 foi o ponto mais sensível do projeto, porque o comportamento final do robô depende de parâmetros espalhados por quatro servidores (`controller_server`, `planner_server`, `behavior_server` e `bt_navigator`) e por dois costmaps.

- O `DWBLocalPlanner` precisou de calibração de críticos (`PathAlign`, `PathDist`, `GoalAlign`, `BaseObstacle`, `RotateToGoal`) e de amostragem (`vx_samples`, `vtheta_samples`, `sim_time`). Com valores iniciais, o robô cortava cantos encostando nas estantes e oscilava em corredor estreito.
- O `SimpleGoalChecker` foi configurado com `xy_goal_tolerance: 0.28` e `yaw_goal_tolerance: 3.14`: como o avaliador não exige orientação final, exigir yaw obrigaria manobras de rotação desnecessárias perto das prateleiras. Já o `SimpleProgressChecker` (`required_movement_radius: 0.25`, `movement_time_allowance: 22.0`) precisou ser afrouxado para não disparar recuperação durante as paradas de espera dos obstáculos móveis.
- O `bt_navigator` não usa a árvore padrão do Nav2: a árvore foi substituída via `RewrittenYaml` (`default_nav_to_pose_bt_xml`) por `navigate_warehouse.xml`, que replaneja a 2.5 Hz e troca recuperações agressivas (`Spin`) por `Wait` curto.
- Houve conflito de tolerância de TF: o AMCL estava com `transform_tolerance: 1.0` enquanto os costmaps usavam `0.5`. Isso permitia que o costmap consumisse transformadas defasadas e produzia deslocamento sistemático na aproximação da estação.
- A meta enviada ao Nav2 nem sempre é a coordenada exata da estação: a skill `NavigateToStation` consulta o costmap global e desloca a meta para fora da inflação, voltando ao centro apenas nas retentativas.

### 8.2. Travamentos do computador durante a execução

Com a pilha completa (Gazebo Classic + Nav2 em composição + AMCL + RViz + Groot + três obstáculos móveis), a máquina saturava a CPU e, em alguns casos, travava.

- Causas identificadas: física do Gazebo Classic somada a três modelos com colisão física reposicionados continuamente por `/gazebo/set_entity_state`; AMCL com até 2000 partículas; `RViz2` e `PublisherZMQ` do Groot no mesmo host; e processos órfãos de execuções anteriores acumulando (`gzserver`, `gzclient`, `bt_executor`, `warehouse_planner`).
- Efeito em cascata: quando o ciclo do `controller_server` perde o período, o `nav_bridge` recebe comando atrasado, a navegação falha e a BT entra em retentativa. Como as skills são chamadas por serviço síncrono com timeout de 5 s, o tick também atrasa.
- Mitigações aplicadas: `use_composition: True` no bringup do Nav2 (menos overhead de DDS, mesmo custo total de CPU); desativação do Groot (`groot:=false`) e do RViz (`rviz:=false`) nas execuções de teste; limpeza obrigatória de processos residuais antes de cada rodada; e redução de carga quando necessário (partículas do AMCL e taxa do controlador).


### 8.3. Implementação da árvore de comportamentos

- Foi necessário criar dois tipos de nó remoto no C++: `RemoteConditionNode` (que só faz `tick`) e `RemoteActionNode` (que mapeia `onStart/onRunning/onHalted` para `start/tick/halt`). Toda a máquina de estados real ficou no Python, o que exige disciplina para que `halt` limpe corretamente o estado (cancelar goal, zerar estágio do plano, limpar flags).
- O ponto mais delicado foi a semântica reativa: para o replanejamento funcionar em um tick, a condição `IsPlanUpToDate` precisa ficar **acima** da execução no `ReactiveFallback`, e o `halt` do galho de navegação precisa cancelar o goal do Nav2. Um erro de ordenação na árvore fazia o robô terminar a viagem para uma estação que acabara de ser bloqueada.
- A chamada síncrona ao serviço (timeout de 5 s) dentro de um tick de 125 ms é uma limitação estrutural: se o nó Python estiver ocupado, o tick atrasa e o `RetryUntilSuccessful` não protege contra isso.
- Também foi preciso alinhar o critério de sucesso: o Nav2 frequentemente retornava `SUCCEEDED` antes de o avaliador aceitar a chegada. A solução foi considerar sucesso somente o evento `ARRIVED` e implementar retentativa com correção de meta e passo curto na direção da estação.
- Houve ainda o problema de corrida no evento dinâmico: o callback de `DYNAMIC_CHANGE` cancela o goal e zera a tarefa atual fora do tick, então todo handler precisou ser escrito para tolerar `current_task_id = None` no meio da execução.

### 8.4. Dificuldade em desviar dos objetos móveis

Os obstáculos móveis do desafio atravessam os corredores e têm colisão física. O DWB, por ser um controlador de amostragem sem predição, não reage bem a um objeto que cruza o caminho.

- O `obstacle_layer` do costmap local atualiza a 10 Hz e o costmap tem apenas 5 × 5 m. Um carrinho a `1.2 m/s` percorre mais de um metro entre duas atualizações, e a trajetória avaliada pelo DWB (`sim_time: 1.6 s`) pode não conter o obstáculo.
- Aumentar a inflação (`inflation_radius: 0.42`) e o peso do crítico `BaseObstacle` reduziu o encostão, mas deixou o robô excessivamente conservador em corredores estreitos, às vezes bloqueando a passagem por conta própria.
- A solução que funcionou foi em camadas: costmap + DWB para o desvio reativo, um nó dedicado (`nav_bridge`) para detectar movimento no LiDAR e executar o "Parar e Observar", e recuperações curtas na BT de navegação. Ainda assim, quando o carrinho vem de trás — justamente o setor fora do LiDAR de 180° — o robô não tem como reagir antes de girar.

---

## 9. O Que Pode Ser Melhorado

1. **Robustez do AMCL.** Ativar recuperação de partículas (`recovery_alpha_fast: 0.1`, `recovery_alpha_slow: 0.001`), habilitar `do_beamskip: true` para lidar com oclusão por obstáculos móveis, reduzir `transform_tolerance` de `1.0` para `0.4` e ligar `initial_pose` aos argumentos `x/y/yaw` do launch (hoje ela é fixa em `0,0,0`). Sem isso, um empurrão forte em corredor pode deixar o robô perdido até uma relocalização manual.
2. **Controlador local preditivo (MPPI).** O pacote `nav2_mppi_controller` já está disponível no Nav2 1.1.20 instalado. A troca é de configuração (bloco `FollowPath`), com ganho esperado justamente em obstáculos móveis, por respeitar limites de aceleração e avaliar trajetórias futuras. Requer ajuste de `batch_size`/`time_steps` por causa do custo de CPU no Gazebo Classic.
3. **LiDAR 360° em todos os perfis e ré liberada.** Usar 360°/720 raios também no mapeamento e permitir `min_vel_x < 0` no DWB (ou um comportamento de ré dedicado), para o robô conseguir sair de situação de encurralamento sem gastar tempo girando.
4. **Skills assíncronas.** Substituir o serviço síncrono `/warehouse_bt/step` por actions com feedback, eliminando o bloqueio de até 5 s dentro do tick da árvore.
5. **Fusão de odometria no caminho da solução.** O EKF (`robot_localization`) já está configurado na prática 05.1, mas não é usado no bringup do Projeto Final. Fundir rodas + IMU reduziria a dependência do AMCL.
6. **Costmap local maior e horizonte compatível.** Um costmap local de 5 × 5 m com velocidade de 1.2 m/s deixa pouca margem de antecipação. Aumentar a janela (ou reduzir a velocidade máxima) melhora a previsão de obstáculos.
7. **Infraestrutura de execução.** Um `systemd`/script de limpeza automática de processos órfãos e um perfil `headless` oficial para máquinas sem GPU eliminam a maior parte dos travamentos observados.
8. **Instrumentação contínua.** Rodar o `slam_eval` em toda missão (erro RMS de localização contra `/ground_truth/odom`) e registrar a pontuação em CSV permitiria detectar regressões antes da apresentação.
9. **Concorrência na BT.** Proteger o estado compartilhado entre callbacks ROS e ticks da árvore com sincronização explícita, em vez de depender da ordem de execução do executor single-threaded.
10. **Extras opcionais.** Câmera estéreo ou LiDAR 3D para detecção de obstáculos fora do plano do LiDAR 2D, e um planejador de trajetória local que considere a dinâmica dos carrinhos (previsão de trajetória).

---

## 10. Divisão de Trabalho por Integrante

### Guilherme Rocha
- **Configuração do Nav2**
- **Configuração do AMCL e dos costmaps**
- **Implementação do planejador por Programação Dinâmica**
- **Mapeamento**
- **Testes de pontuação e registro dos resultados**


### Rafael Gomes
- **Configuração do Nav2**
- **Árvore de comportamento**
- **Implementação do planejador por Programação Dinâmica**
- **Modelagem URDF/Xacro do robô e dos sensores**
- **Configuração dos modelos de ruído dos sensores**
- **Configuração do EKF e instrumentação de estimação**
- **Documentação e vídeo**
- **Testes de pontuação e registro dos resultados**

