
from controller import Robot
import math

class RBTManager:
    def __init__(self, cinematica, planeador, logger=None, metodo='numerico'):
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
        self.metodo = metodo
        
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

    def adicionar_movimento(self, alvo_xyz, tipo='MOVL', cotovelo_cima=True):
        """
        Adiciona um ponto à lista de tarefas (Pipeline) do robô.
        tipo: 'MOVL' (Linha reta) ou 'MOVJ' (Arco suave).
        """
        tarefa = {
            'tipo': tipo.upper(),
            'alvo': alvo_xyz,
            'cotovelo': cotovelo_cima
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
            alvo = tarefa['alvo']
            cotovelo = tarefa['cotovelo']
            
            print(f"-> [Tarefa {index+1}/{len(self.pipeline)}] A processar {tipo} para {alvo}...")
            
            # Descobre onde o robô está no início desta tarefa específica
            q_atual = self.ler_juntas_atuais()
            
            # 1. Planeia a Trajetória (Delega para a classe ControloMovimento)
            try:
                if tipo == 'MOVL':
                    trajetoria = self.planeador.movl(alvo, q_atual, self.metodo, cotovelo)
                elif tipo == 'MOVJ':
                    trajetoria = self.planeador.movj(alvo, q_atual, self.metodo, cotovelo)
                else:
                    print(f"[Erro] Tipo de movimento '{tipo}' desconhecido. A ignorar tarefa.")
                    continue
            except Exception as e:
                print(f"[Falha Crítica] Erro ao calcular rota para {alvo}: {e}")
                print("ABORTAR PIPELINE.")
                break # Pára de imediato se houver uma falha física
            
            # 2. Executa a Trajetória no Webots
            passo_atual = 0
            total_passos = len(trajetoria)
            
            # Entra no loop do Webots apenas para esta tarefa
            while self.robot.step(self.timestep) != -1:
                tempo_atual = self.robot.getTime()
                
                # Ação: Mover os motores
                if passo_atual < total_passos:
                    comandos_q = trajetoria[passo_atual]
                    for motor, angulo in zip(self.motores, comandos_q):
                        motor.setPosition(angulo)
                    passo_atual += 1
                
                # Leitura de Sensores e Logs
                thetas_lidos = self.ler_juntas_atuais()
                _, pos_xyz_atual = self.cinematica.cinematica_direta(thetas_lidos)
                
                if self.logger:
                    self.logger.log_step(tempo_atual, thetas_lidos, pos_xyz_atual, alvo)
                
                # Verificação de Chegada ao Destino
                if passo_atual >= total_passos:
                    erro_distancia = math.dist(pos_xyz_atual, alvo)
                    if erro_distancia < 0.01: # Margem de erro de 1cm
                        print(f"    [OK] Alvo {alvo} alcançado com precisão de {round(erro_distancia*1000, 1)}mm.")
                        break # Quebra ESTE loop 'while' e avança para o próximo ponto do 'for'
        
        print("\n[Pipeline] Todas as tarefas concluídas. Robô em repouso.")