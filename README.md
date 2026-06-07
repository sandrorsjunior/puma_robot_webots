# 🤖 Documentação do Projeto: Manipulador Robótico Puma (Webots)

Este projeto implementa o controlo cinemático e o planeamento de trajetórias para um manipulador robótico estilo Puma num ambiente de simulação **Webots**. O sistema está desenhado com uma arquitetura modular baseada em injeção de dependências, separando claramente o motor matemático, o planeador de movimento e o gestor de hardware.

---

## 🏗️ 1. Arquitetura e Relação entre Classes

O sistema segue um paradigma de separação de responsabilidades (SoC - *Separation of Concerns*). A relação flui da seguinte forma:

1. **`main.py` (Orquestrador):** Ponto de entrada. Instancia os módulos matemáticos e utilitários e injeta-os no gestor principal. 
2. **`Kinematic` (Cérebro Matemático):** Entidade base e independente. Responsável pelos cálculos matriciais de Cinemática Direta (FK) e Cinemática Inversa (IK).
3. **`MoveManager` (Planeador):** Depende do `Kinematic`. Usa a IK e FK para gerar trajetórias discretas (série de passos) tanto no espaço das juntas (`MOVJ`) quanto no espaço cartesiano (`MOVL`).
4. **`LoggerRobo` (Telemetria):** Regista os dados de estado e o erro métrico durante a simulação para análise offline.
5. **`RBTManager` (Controlador de Hardware/Simulador):** O módulo central que comunica com a API do Webots. Recebe o `Kinematic`, `MoveManager` e o `LoggerRobo`. Consome as tarefas planeadas e envia os comandos de atuação para os servomotores físicos/simulados, gerindo o ciclo de vida e a estabilização (condições de chegada).
6. **`tasks/pick_place.py` (Tarefas de Alto Nível):** Módulo helper que popula o *pipeline* do robô com macros de movimento lógico (aproximação, agarre, recuo).

---

## 📚 2. Referência Detalhada dos Módulos

### 2.1. `controllers/kinematic/Kinematic.py`
*A classe `Kinematic` isola todos os cálculos trigonométricos e matriciais associados ao modelo geométrico do manipulador.*

**Classe: `Kinematic`**

*   **`__init__(self, L1, L2, L3, tool_displacement, elbow, right)`**
    *   **Descrição:** Configura o modelo de elos do robô e as flags de postura de IK.
    *   **Parâmetros:**
        *   `L1, L2, L3` *(float)*: Comprimentos dos elos baseados no URDF.
        *   `tool_displacement` *(float)*: Distância da junta 5 ao *Tool Center Point (TCP)*.
        *   `elbow` *(str)*: Postura do cotovelo (`"up"` ou `"down"`).
        *   `right` *(bool)*: Configuração de ombro.

*   **Funções Estáticas de Rotação (`rot_x`, `rot_y`, `rot_z`)**
    *   **Descrição:** Geram matrizes de rotação (3x3) elementares para um dado ângulo `q`.

*   **`dh_matrix(theta, d, a, alpha)`**
    *   **Descrição:** *(Estático)* Calcula a Matriz de Transformação Homogénea 4x4 baseada nos parâmetros clássicos de Denavit-Hartenberg.

*   **`forward_kinematics(self, thetas, start)`**
    *   **Descrição:** Calcula a Cinemática Direta para um vetor de ângulos, retornando a pose final.
    *   **Parâmetros:** `thetas` (lista de ângulos), `start` (índice de junta).
    *   **Retorno:** Matriz 4x4.

*   **`fk_tcp(self, q)`**
    *   **Descrição:** Calcula a posição tridimensional `[X, Y, Z]` do TCP garantindo consistência estrita com a IK analítica, compensando offsets de modelação.

*   **Cálculos de Centro de Punho e Cinemática Inversa Analítica**
    *   `calc_target_matrix(roll, pitch, yaw)`: Retorna matriz rotacional a partir de ângulos de Euler.
    *   `get_wrist_center(target_pos, target_R)`: Calcula a posição `[X,Y,Z]` do centro do punho recuando a partir do TCP.
    *   `get_theta_1`, `get_theta_2`, `get_theta_3`: Solucionadores algébrico-geométricos para os eixos principais.
    *   `get_wrist_angles(R, thetas, target_rpy)`: Soluciona as juntas do punho esférico (Theta 4, Theta 5) por projeção vetorial.

*   **`inverse_kinematics(self, target_pos, target_rpy)`**
    *   **Descrição:** Resolve a pose completa da ferramenta (Cérebro principal de IK).
    *   **Parâmetros:** `target_pos` *(lista [X, Y, Z])*, `target_rpy` *(lista [Roll, Pitch, Yaw])* em radianos.
    *   **Retorno:** Array NumPy com 5 ângulos (em radianos) para os motores.

---

### 2.2. `controllers/move/MoveManager.py`
*Fornece algoritmos de interpolação para transição suave de pontos.*

**Classe: `MoveManager`**

*   **`__init__(self, cinematica, passos_resolucao=100)`**
    *   **Parâmetros:** `cinematica` *(Kinematic)*, `passos_resolucao` *(int)* - Número de frames/discretização de cada trajetória.

*   **`movj(self, alvo_xyz, alvo_rpy, q_atual)`**
    *   **Descrição:** Cria um movimento não linear no espaço cartesiano, mas linear no espaço das juntas (rápido, não colide consigo mesmo, movimento em "arco").
    *   **Implementação:** Resolve IK apenas para o alvo final e interpola linearmente entre `q_atual` e `q_alvo`.

*   **`movl(self, alvo_xyz, alvo_rpy, q_atual)`**
    *   **Descrição:** Cria uma linha reta cartesiana estrita para a ponta da ferramenta. Essencial para aproximação final e manipulação.
    *   **Implementação:** Define pequenos passos de distância no espaço tridimensional e resolve IK iterativamente para cada milímetro do caminho.

---

### 2.3. `controllers/RBTManager/RBTManager.py`
*A ponte direta com o simulador (Webots). Gere estados e o loop da física.*

**Classe: `RBTManager`**

*   **`__init__(self, cinematica, planeador, logger=None)`**
    *   **Descrição:** Inicializa a API do Webots, instanciando os ponteiros dos motores e dependências lógicas.

*   **`_inicializar_hardware(self)`**
    *   **Descrição:** Descobre dispositivos físicos na simulação (e.g., `motor1`, `position_sensor_1`) e define os seus *timesteps*.

*   **`ler_juntas_atuais(self)`**
    *   **Retorno:** Array atualizado com o valor real dos *encoders* em radianos.

*   **`adicionar_movimento(self, alvo_xyz, alvo_rpy, tipo='MOVL')`**
    *   **Descrição:** Agenda um ponto na `self.pipeline` para execução futura.

*   **`executar_pipeline(self)`**
    *   **Descrição:** O ciclo de vida principal. Por cada tarefa no pipeline:
        1. Chama o `MoveManager` para calcular arrays de trajetória.
        2. Itera o loop de passo do Webots enviando ângulos aos servos.
        3. Invoca o log via `LoggerRobo`.
        4. Verifica estabilização: Compara o vetor de juntas atual vs final, lidando com erros residuais (< 0.05 rad) ou disparando *timeout* de estabilização pós-movimento.

---

### 2.4. `controllers/kinematic/LoggerRobo.py`
*Sistema passivo de gravação de dados.*

**Classe: `LoggerRobo`**

*   **`__init__(self, filename)`**
    *   **Descrição:** Garante a existência do diretório recursivamente e inicializa os flags.

*   **`log_step(self, tempo, thetas_atuais, posicao_atual, alvo_xyz)`**
    *   **Descrição:** Adiciona o estado momentâneo do braço ao CSV (Tempo, Q1-Q5, Posição Real, Posição Alvo e Cálculo de Erro Euclidiano). O ficheiro é aberto/fechado em modo *append*.

---

### 2.5. `tasks/pick_place.py`
*Rotinas aplicacionais de topo.*

*   **`planear_pick_and_place(gestor_robo, pos_pick, pos_place, orientacao_rpy, offset_z=0.5)`**
    *   **Descrição:** Cria macros de manipulação em 3 fases (Aproximação alta -> Descer ao objeto -> Subir com objeto) para as zonas *Pick* e *Place*.
    *   **Parâmetros:**
        *   `gestor_robo`: Instância do `RBTManager`.
        *   `pos_pick`, `pos_place`: Vetores `[X, Y, Z]` de objetivo.
        *   `orientacao_rpy`: Vetor de atitude constante `[Roll, Pitch, Yaw]`.
        *   `offset_z`: Delta de altura usado para as vias horizontais seguras para não varrer os objetos do chão (`MOVJ`).

---

### 2.6. `main.py`
*O script de configuração central.*

*   **`fit_pos_target(alvo_xyz, x_z_offset=0, y_offset=0, z_offset=2)`**
    *   **Descrição:** Função *helper* para compensar deslocamentos de frame (base ou objeto em simulação).

*   **`fit_rot_target(alvo_rpy, ...)`**
    *   **Descrição:** *Helper* para calibração de atitude (retorna inalterado na versão atual).

*   **`main()`**
    *   **Descrição:** Função de execução síncrona:
        1. Monta o ambiente.
        2. Configura a instância cinemática do Puma com dimensões calibradas.
        3. Delega o plano logístico para `planear_pick_and_place`.
        4. Dispara a simulação com `gestor_robo.executar_pipeline()`.