from controller import Robot
import math

class RBTManager:
    def __init__(self, cinematica, planeador, logger=None):
        """
        Injeção de Dependências: O Gestor recebe os 'cérebros' criados no main.
        """
        print("[Sistema] A inicializar o RBTManager...")
        
        # 1. Configuração do Webots
        self.robot = Robot()
        self.timestep = int(self.robot.getBasicTimeStep())
        
        # 2. Injeção de Módulos Matemáticos e de Registo
        self.cinematica = cinematica
        self.planeador = planeador
        self.logger = logger
        
        # 3. Listas de Hardware e Gestão de Tarefas
        self.motores = []
        self.sensores = []
        self.pipeline = [] # Lista que guardará os alvos (A trajetória macro)
        
        # Inicializa fisicamente os componentes
        self._inicializar_hardware()

    def _inicializar_hardware(self):
        """Liga e mapeia os motores e sensores do Webots."""
        for i in range(1, 6):
            motor = self.robot.getDevice(f'motor{i}')
            sensor = self.robot.getDevice(f'position_sensor_{i}')
            sensor.enable(self.timestep)
            self.motores.append(motor)
            self.sensores.append(sensor)
            
        # O Webots precisa de um passo inicial para que os sensores comecem a ler valores
        self.robot.step(self.timestep)
        print("[Sistema] Hardware inicializado e sensores ativos.")

    def ler_juntas_atuais(self):
        """Lê os sensores e devolve os ângulos atuais em radianos."""
        return [sensor.getValue() for sensor in self.sensores]

    def adicionar_movimento(self, alvo_xyz, alvo_rpy, tipo='MOVL'):
        """
        Adiciona um ponto à lista de tarefas (Pipeline) do robô.
        tipo: 'MOVL' (Linha reta) ou 'MOVJ' (Arco suave).
        """
        tarefa = {
            'tipo': tipo.upper(),
            'alvo_xyz': alvo_xyz,
            'alvo_rpy': alvo_rpy
        }
        self.pipeline.append(tarefa)
        print(f"[Pipeline] Adicionado {tarefa['tipo']} para o ponto {alvo_xyz}.")

    def executar_pipeline(self):
        """
        Consome a lista de tarefas uma a uma, gerando as trajetórias e movendo os motores.
        """
        if not self.pipeline:
            print("[Aviso] O pipeline está vazio. Nada para executar.")
            return

        print("\n==========================================")
        print(f" A INICIAR EXECUÇÃO (Tarefas: {len(self.pipeline)})")
        print("==========================================\n")

        # Itera sobre cada ponto alvo adicionado
        for index, tarefa in enumerate(self.pipeline):
            tipo = tarefa['tipo']
            alvo_xyz = tarefa['alvo_xyz']
            alvo_rpy = tarefa['alvo_rpy']
            
            print(f"-> [Tarefa {index+1}/{len(self.pipeline)}] A processar {tipo} para {alvo_xyz}...")
            
            # Descobre onde o robô está no início desta tarefa específica
            q_atual = self.ler_juntas_atuais()
            
            # 1. Planeia a Trajetória (Delega para a classe MoveManager)
            try:
                if tipo == 'MOVL':
                    trajetoria = self.planeador.movl(alvo_xyz, alvo_rpy, q_atual)
                elif tipo == 'MOVJ':
                    trajetoria = self.planeador.movj(alvo_xyz, alvo_rpy, q_atual)
                else:
                    print(f"[Erro] Tipo de movimento '{tipo}' desconhecido. A ignorar tarefa.")
                    continue
            except Exception as e:
                print(f"[Falha Crítica] Erro ao calcular rota para {alvo_xyz}: {e}")
                print("ABORTAR PIPELINE.")
                break # Pára de imediato se houver uma falha física
            
            # 2. Executa a Trajetória no Webots
            passo_atual = 0
            total_passos = len(trajetoria)
            passos_espera = 0 # Variável nova para Timeout
            
            # Entra no loop do Webots apenas para esta tarefa
            while self.robot.step(self.timestep) != -1:
                tempo_atual = self.robot.getTime()
                
                # Ação: Mover os motores
                if passo_atual < total_passos:
                    comandos_q = trajetoria[passo_atual]
                    for motor, angulo in zip(self.motores, comandos_q):
                        motor.setPosition(angulo)
                    passo_atual += 1
                else:
                    # Se já enviamos todos os comandos, começamos a contar o tempo de espera
                    passos_espera += 1
                
                # Leitura de Sensores e Logs
                thetas_lidos = self.ler_juntas_atuais()
                
                # Cinemática Direta: Retorna Matriz 4x4, extraímos a coluna de translação
                T_atual = self.cinematica.forward_kinematics(thetas_lidos, 0)
                pos_xyz_atual = [T_atual[0, 3], T_atual[1, 3], T_atual[2, 3]]
                
                if self.logger:
                    self.logger.log_step(tempo_atual, thetas_lidos, pos_xyz_atual, alvo_xyz)
                
                # Verificação de Chegada ao Destino
                if passo_atual >= total_passos:
                    # Calcula o erro de juntas (radianos) em vez de apenas distância cartesiana
                    q_final = trajetoria[-1]
                    erro_juntas = math.dist(thetas_lidos, q_final)
                    erro_distancia = math.dist(pos_xyz_atual, alvo_xyz)
                    
                    # Condição de Saída 1: O robô chegou fisicamente muito perto
                    if erro_juntas < 0.05 or erro_distancia < 0.02:
                        print(f"    [OK] Alvo alcançado com sucesso.")
                        break # Quebra ESTE loop 'while' e avança para a próxima tarefa
                    
                    # Condição de Saída 2: Timeout de Segurança (aprox. 3-4 segundos de espera)
                    if passos_espera > 150:
                        print(f"    [Aviso] Timeout de estabilização. Avançar forçadamente. Erro pos: {round(erro_distancia*1000, 1)}mm.")
                        break
        
        print("\n[Pipeline] Todas as tarefas concluídas. Robô em repouso.")