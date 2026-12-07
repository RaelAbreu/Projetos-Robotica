# Robótica: transporte de pacotes no galpão

Entrega final da disciplina de Robótica. O robô `my_robot`, construído ao longo das práticas,
cumpre a tarefa do [warehouse_task_challenge](https://github.com/davihdsantos/warehouse_task_challenge)
no galpão [AWS RoboMaker Small Warehouse](https://github.com/aws-robotics/aws-robomaker-small-warehouse-world):
planeja a ordem das tarefas, navega com o **Nav2**, desvia de três obstáculos móveis usando só o
lidar, coleta, entrega e inspeciona, e replaneja quando uma área de entrega é bloqueada no meio
da prova. A decisão fica numa **árvore de comportamentos** no **BehaviorTree.CPP**.

ROS 2 Humble, Gazebo Classic 11, com o ruído dos sensores e do movimento ligado
(`escala_ruido:=1.0`).

**Resultado** (5 provas completas seguidas, com sorteio das estações e das tarefas, obstáculos
móveis e evento dinâmico): **5 de 5 concluídas, 29,54 de 30 pontos em média, nenhum contato com
os obstáculos**. Detalhes em [Resultados](#resultados).

## Sumário

1. [Vídeo de uma execução de sucesso](#vídeo-de-uma-execução-de-sucesso)
2. [Como compilar e executar](#como-compilar-e-executar)
3. [Papel de cada prática na tarefa final](#papel-de-cada-prática-na-tarefa-final)
4. [Como a solução funciona](#como-a-solução-funciona)
5. [Resultados](#resultados)
6. [Principais problemas encontrados](#principais-problemas-encontrados)
7. [O que pode ser melhorado](#o-que-pode-ser-melhorado)
8. [O que cada integrante fez](#o-que-cada-integrante-fez)

## Vídeo de uma execução de sucesso

**Vídeo:** [execução da prova completa (Google Drive)](https://drive.google.com/file/d/16rsCTNUnksyJBN5ebSnPPvWTCcPMUxLH/view)

Pontuação da execução do vídeo:

| Critério | Pontos |
|---|---|
| Planejamento e dependências | 8 / 8 |
| Eficiência da sequência | 5 / 5 |
| Execução das operações | 8 / 8 |
| Replanejamento dinâmico | 6 / 6 |
| Eficiência temporal | 2,15 / 3 |
| **Total** | **29,15 / 30** |

Tempo de prova: 170,49 s. 

## Estrutura do repositório

| Pasta | O que é |
|---|---|
| [`projeto_final/`](projeto_final) | **Pacote da entrega final** (Python): robô, localização, mapa, Nav2, desvio dos obstáculos, cliente do avaliador e as habilidades da árvore. O [README dele](projeto_final/README.md) documenta cada parte em detalhe |
| [`projeto_final_bt/`](projeto_final_bt) | **Árvore de comportamentos** (C++, BehaviorTree.CPP v3): o XML da árvore e o nó que a executa |


## Como compilar e executar

### Dependências

- Ubuntu 22.04, **ROS 2 Humble** (desktop) e **Gazebo Classic 11** (`ros-humble-gazebo-ros-pkgs`).
- Pacotes ROS: `gazebo_ros2_control`, `ros2_control` com o `diff_drive_controller`,
  `robot_localization`, `slam_toolbox`, **Nav2** (`navigation2`, `nav2_bringup`),
  BehaviorTree.CPP v3 (vem com o Nav2) e `py_trees` (versão reserva da árvore).
- Python: NumPy, SciPy e Pillow.
- Externos, clonados no mesmo workspace: o mundo
  [aws-robomaker-small-warehouse-world](https://github.com/aws-robotics/aws-robomaker-small-warehouse-world)
  (branch `ros2`) e o [warehouse_task_challenge](https://github.com/davihdsantos/warehouse_task_challenge).

O `rosdep` instala as dependências a partir dos `package.xml`.

### Compilar

```bash
# 1. Este repositório, o mundo do galpão e o desafio
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/adrianelopes/ROBOTICA.git
git clone --depth 1 --branch ros2 https://github.com/aws-robotics/aws-robomaker-small-warehouse-world.git
git clone https://github.com/davihdsantos/warehouse_task_challenge

# 2. Dependências e compilação. O --base-paths deixa as práticas de fora: elas têm pacotes
#    com nomes repetidos.
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src/aws-robomaker-small-warehouse-world src/warehouse_task_challenge src/ROBOTICA/projeto_final src/ROBOTICA/projeto_final_bt --ignore-src -r -y
colcon build --base-paths src/aws-robomaker-small-warehouse-world src/warehouse_task_challenge src/ROBOTICA/projeto_final src/ROBOTICA/projeto_final_bt
```

Em cada terminal novo:

```bash
source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash && source /usr/share/gazebo/setup.bash
```

### Executar

```bash
# Terminal 1: a arena. Na avaliação, configurada pelo challenge.yaml:
ros2 launch warehouse_task_challenge arena.launch.py
#   (para testar com a configuração completa da prova, sem editar o challenge.yaml:
#    ros2 launch projeto_final arena_teste.launch.py perfil:=arena_tarefa.yaml)

# Terminal 2: a solução inteira (robô, localização, Nav2, desvio e a árvore)
ros2 launch projeto_final solucao.launch.py
```

Para a prova completa, valendo 30 pontos, o `config/challenge.yaml` do `warehouse_task_challenge`
precisa estar assim (no padrão do professor a missão é fixa, sem evento dinâmico e com a
sequência automática, e o máximo é 21 pontos):

```yaml
challenge:
  robot_name: "my_robot"
  require_plan_submission: true   # a equipe envia o plano
simulation:
  mapping_mode: false
dynamic_obstacles:
  enabled: true                   # os três obstáculos móveis
mission:
  randomize: true                 # estações e tarefas sorteadas
dynamic_event:
  enabled: true                   # bloqueio de uma PACK no meio da prova
```

O `arena_teste.launch.py perfil:=arena_tarefa.yaml` aplica essas mesmas mudanças sem editar o
arquivo do professor.

A árvore espera sozinha o Nav2 ficar ativo, chama o `/challenge04/start` e cumpre a missão. No
fim, o terminal mostra cada tarefa, as recusas e o placar. Opções do `solucao.launch.py`:
`rviz:=false`, `groot:=false` (monitor do Groot) e `arvore:=py_trees` (a versão reserva da
árvore).

Para medir várias provas seguidas, sem janela do Gazebo (feche qualquer Gazebo antes):

```bash
cd ~/ros2_ws/src
ros2 run projeto_final medir_rodadas --ros-args -p rodadas:=5
```

### Testes automáticos

Sem simulador:

```bash
cd ~/ros2_ws/src/ROBOTICA/projeto_final && python3 -m pytest test
```

## Papel de cada prática na tarefa final

| Prática | O que a prática pedia | Onde aparece na tarefa final |
|---|---|---|
| 01: ROS 2 e Gazebo (`model_description`) | Instalação do ROS 2 e do Gazebo, tutoriais e o pacote `model_description`, com o robô modelado em SDF (chassis, rodas, rodízio e malha) e um launch que o carrega no Gazebo | É a origem do robô `my_robot` da entrega (`projeto_final/models/my_robot`). Na final, as rodas foram para o centro do chassis, para o robô girar em volta do `chassis` (o frame do Nav2 e dos EKFs) |
| 02: controle de movimento (`02_controle_movimento`) | Modelo convertido para URDF; `gazebo_ros2_control` com o `diff_drive_controller` (atrito, inércia, raio e distância das rodas) comandado pelo `/cmd_vel`; teleoperação pelo teclado | Os mesmos controladores (`config/controllers.yaml`) e o repasse do `/cmd_vel`: o Nav2 publica o `/cmd_vel` e as rodas executam |
| 03: controle de trajetória (`03_controle_trajetoria`) | Controle de pose (contínuo e com três manobras), seguimento de waypoints lidos de um YAML e trajetória em 8 em malha aberta e com feedforward | O `percurso_teste` (rota fixa para testar a localização) e a rota automática do mapeamento seguem waypoints de um YAML. Na prova, o controlador do Nav2 (DWB) faz o papel do controle de trajetória |
| 04: sensores (`04_sensores`) | IMU, GPS (com conversão para X e Y), câmera RGB e lidar 2D frontal, todos com ruído, e a árvore TF do robô | Os mesmos sensores e ruídos no robô da final, e a árvore TF `map -> odom -> chassis -> sensores`. O lidar de 180° foi decisivo: ré limitada, travessia das faixas dos obstáculos de frente e previsão dos obstáculos que saem da vista |
| 05.1: estimação de estados (`05_01_estimacao_estados`) | Filtro de Kalman do `robot_localization` estimando (x, y, θ), comparado com a pose real do Gazebo e com os sensores brutos | Os dois EKFs da localização (rodas + IMU no `ekf_local`, e + GPS no `ekf_global`), que dão a pose do robô ao Nav2 e à árvore (sem AMCL) |
| 05.2: SLAM (`05_02_slam`) | `slam_toolbox` com ruído no lidar e na odometria, e o teste do robô sequestrado | O mapa do galpão, feito com a configuração dessa prática. Na final, o GPS no `ekf_global` dá a referência absoluta que a odometria relativa da prática não tinha |

## Como a solução funciona

```
sensores com ruído ──> EKFs (map -> odom -> chassis) ──┐
(IMU, GPS, lidar,                                      │
 rodas)                mapa do galpão (SLAM) ──────────┼──> Nav2 ──> /cmd_vel ──> rodas
                       rastreador de obstáculos ───────┘     ^
                       (só lidar: previsão e faixas)         │
                                                             │ objetivos
              avaliador  <──>       cliente       <──> habilidades <──> árvore de comportamentos
         (/challenge04/...)  (comandos e eventos)        (Python)         (BehaviorTree.CPP, C++)
```

| Etapa | O que faz | Detalhes (`projeto_final/README.md`) |
|---|---|---|
| Localização | Dois EKFs (`robot_localization`): rodas + IMU no `ekf_local` e + GPS no `ekf_global` | [Localização e árvore TF](projeto_final/README.md#localização-issue-02) |
| Mapa | `slam_toolbox` numa rota automática pelo galpão; mapa de navegação com os painéis das estantes desenhados | [Mapa do galpão com SLAM](projeto_final/README.md#mapa-issue-03) |
| Navegação | Nav2 sem AMCL, DWB com o retângulo do robô, ponto de aproximação para estações sorteadas perto dos painéis | [Configurar o Nav2](projeto_final/README.md#navegação-issue-04) |
| Obstáculos móveis | Rastreador só com o lidar: prevê onde cada obstáculo vai estar, aprende as faixas por onde eles passam e evita ficar parado nelas | [Desvio dos obstáculos móveis](projeto_final/README.md#obstáculos-móveis-issue-05) |
| Avaliador | Cliente dos serviços, comandos e eventos da prova | [Cliente do avaliador](projeto_final/README.md#cliente-do-avaliador-issue-06) |
| Árvore | Planeja, navega, espera a chegada, conclui e replaneja no evento dinâmico | [Árvore de comportamentos da tarefa](projeto_final/README.md#árvore-de-comportamentos-da-tarefa-issue-07) |
| Plano | Ordem ótima das tarefas com as dependências; replanejamento sem nunca pedir a estação bloqueada | [Ordem ótima e replanejamento](projeto_final/README.md#ordem-ótima-e-replanejamento-issue-08) |
| Integração | Um launch para tudo e a medição de várias provas | [Integração e medição da pontuação](projeto_final/README.md#integração-e-medição-da-pontuação-issue-09) |

## Resultados

Medição com o `medir_rodadas`, numa das máquinas da equipe: 5 provas seguidas, árvore BehaviorTree.CPP, configuração da prova
(`arena_tarefa.yaml`: estações e tarefas sorteadas, obstáculos móveis, evento dinâmico aos 45 s e
plano enviado pela equipe), Gazebo sem janela.

| Rodada | Semente | Fim | Placar | Tempo | Contatos | Folga mínima (cart_1 / cart_2 / drum_1) |
|---|---|---|---|---|---|---|
| 1 | 859179929 | `COMPLETED` | 29,59 / 30 | 82 s | 0 | 0,78 / 0,71 / 0,92 m |
| 2 | 909109938 | `COMPLETED` | 29,41 / 30 | 119 s | 0 | 0,94 / 0,57 / 3,14 m |
| 3 | 1766368091 | `COMPLETED` | 29,53 / 30 | 95 s | 0 | 0,34 / 0,92 / 0,61 m |
| 4 | 2029219753 | `COMPLETED` | 29,61 / 30 | 78 s | 0 | 1,50 / 0,64 / 2,74 m |
| 5 | 1983585443 | `COMPLETED` | 29,55 / 30 | 90 s | 0 | 0,89 / 0,58 / 0,36 m |

Em todas: planejamento 8/8, sequência 5/5, execução 8/8 e replanejamento 6/6. O que falta para
30 é a eficiência temporal, que cai com o tempo de prova.

## Principais problemas encontrados

1. **Rodas fora do centro do chassis.** Com as rodas em x = 0,1 m, o chassis andava 0,2 m a cada
   meia volta com o robô girando parado, e nem a odometria nem o EKF percebiam. As rodas foram
   para x = 0, com um rodízio na frente e outro atrás.
2. **As estantes só têm painéis.** A colisão das estantes no Gazebo são painéis verticais finos,
   e três estações (RACK_B, C e D) ficam atrás deles, no vão. O mapa do SLAM mostra os painéis
   com falhas e sombras. Fizemos um mapa de navegação com os painéis desenhados a partir do
   mundo da AWS. No sorteio, uma estação pode cair colada num painel, e o robô chegava mas não
   conseguia girar para sair: daí o **ponto de aproximação**.
3. **Lidar só à frente (180°).** Dar ré é andar às cegas: a ré ficou curta e lenta. Os
   obstáculos móveis chegam pelas costas: a árvore cruza as faixas deles de frente e não espera
   parada dentro delas.
4. **Obstáculos móveis no costmap.** Cada posição vista de um carrinho ficava marcada como
   obstáculo e bloqueava a PACK_A por quase um minuto. O rastreador passou a tirar os obstáculos
   móveis do costmap global e a marcar onde eles **vão estar** nos próximos 2 s.
5. **Robô parado na faixa da PACK_A.** Numa medição, o carrinho bateu no robô parado durante três
   entregas seguidas na PACK_A. Agora, ao chegar numa estação dentro de uma faixa, o robô vai
   para um refúgio fora dela e conclui as entregas enquanto sai (o avaliador mantém a chegada).
6. **CPU cheia.** Com o Gazebo, o Nav2 e o RViz juntos, prazos de 20 ms do Nav2 estouravam e o
   robô dava "chegou" a 2,5 m da estação. Os prazos foram aumentados e a árvore desconfia de um
   "chegou" longe do objetivo.
7. **Falhas intermitentes do DDS.** Às vezes uma resposta de serviço se perde ao subir a
   simulação: o controlador das rodas não recebe o URDF, ou o Nav2 não ativa. A árvore agora
   repete as perguntas ao Nav2; quando o próprio Nav2 ou o controlador não sobem, é preciso fechar
   tudo e abrir de novo.
8. **Penalidade do replanejamento.** Um único `navigate` para a estação bloqueada zera os 6
   pontos do replanejamento. A árvore interrompe a ida em andamento quando chega o evento e
   confere as bloqueadas antes de cada pedido.
9. **Controlador do Nav2 sem TF em outra máquina.** Na máquina de outro integrante, o
   `controller_server` do Nav2 deixou de receber o `map -> odom` pouco depois do início da prova
   (o EKF continuava publicando normalmente) e o robô não chegava mais às estações: nenhuma prova
   completa em 7. Com a CPU cheia acontece mais, mas não é só isso (aconteceu também com a
   máquina folgada), nem a memória compartilhada do DDS (com o DDS só por UDP também aconteceu).
   A causa ainda não foi encontrada.

## O que pode ser melhorado

| O quê | Como |
|---|---|
| Robô travado na frente da RACK_D (1 vez em 12 provas medidas): a árvore repetiu a mesma ida até o tempo acabar | Quando uma estação não é alcançada, passar para outra tarefa liberada e voltar depois, por outro caminho |
| Cerca de 1,5 s entre uma tarefa e a próxima (ida e volta entre a árvore em C++ e as habilidades em Python) | Rodar a preparação da árvore uma vez só, ou passar as folhas mais rápidas para o C++ |
| As faixas dos obstáculos são aprendidas do zero em cada prova: na primeira passagem não há custo extra nem refúgio | Guardar as faixas aprendidas em provas anteriores e carregá-las no início |
| Margem da chegada: o EKF global erra até 0,23 m com o robô parado (segue o ruído do GPS) | Ajustar a confiança no GPS no `ekf_global` e diminuir a tolerância de chegada do Nav2 |
| Duas versões da árvore (BehaviorTree.CPP e a reserva em `py_trees`) com as mesmas folhas | Remover a reserva depois da apresentação |
| Groot: o monitor ao vivo precisa do Groot 1, que não vem com o ROS Humble | Documentar a instalação ou gravar a árvore rodando para a apresentação |
| Controlador do Nav2 que para de receber o TF numa das máquinas | Comparar as versões do ROS, do Nav2 e do Fast DDS entre as máquinas, testar outro DDS (CycloneDDS) e fazer a árvore detectar o TF parado e reiniciar o controlador |

## O que cada integrante fez

### Adriane Lopes

- **Localização e árvore TF:** os dois EKFs (rodas + IMU, e + GPS), a conversão do GPS para
  X e Y, a orientação pela IMU, o ruído dos sensores, a medição do erro de pose e o percurso de
  teste.
- **Mapa do galpão com SLAM:** a configuração do `slam_toolbox`, a rota automática de
  mapeamento, os launches do mapeamento, o mapa do galpão e a conferência das estações no mapa.
- **Configurar o Nav2:** Nav2 sem AMCL, com o DWB conferindo o retângulo inteiro do robô, o
  mapa de navegação com os painéis das estantes desenhados, o ponto de aproximação para as
  estações sorteadas perto dos painéis, a ré curta e lenta e a ferramenta que mede a chegada a
  cada estação.

### Fernanda Azevedo

- **Pacote final e robô no galpão:** o pacote `projeto_final`, o modelo do robô (URDF, malha e
  sensores) inserido na arena e o repasse do `/cmd_vel`.
- **Mapa do galpão com SLAM:** a rota de mapeamento pelos vãos das estantes, o mapa refeito e a
  conferência do alinhamento do mapa pelos painéis das estantes.
- **Árvore de comportamentos da tarefa:** a versão em BehaviorTree.CPP (pacote
  `projeto_final_bt`, com o XML da árvore e o executor em C++) e as habilidades em Python.
- **Ordem ótima e replanejamento:** o caso do evento dinâmico chegando com o robô a caminho da
  área de entrega que vai ser bloqueada.
- **Integração e medição da pontuação:** o launch único da solução, a medição de várias provas
  seguidas, o refúgio fora das faixas dos obstáculos e o fim da prova.

### Renan Abreu B. Freire

- **Configurar o Nav2:** as rodas no centro do chassis, com um segundo rodízio (o robô se
  deslocava ao girar parado).
- **Desvio dos obstáculos móveis:** o rastreador que usa só o lidar, a previsão de onde cada
  obstáculo vai estar, as faixas dos obstáculos no costmap e a medição da folga até eles.
- **Cliente do avaliador:** o cliente dos serviços, comandos e eventos da prova, o cálculo da
  ordem ótima das tarefas com as dependências e o teleporte para testar sem o Nav2.
- **Árvore de comportamentos da tarefa:** a primeira versão da árvore, em `py_trees`, e a ponte
  com o Nav2 (navegador).
