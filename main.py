from controller import Robot
import math

from controllers.kinematic.Kinematic import Kinematic
from controllers.kinematic.LoggerRobo import LoggerRobo
from controllers.move.MoveManager import MoveManager # Importar a nova classe

def main():
    robot = Robot()
    timestep = int(robot.getBasicTimeStep())
    
    cinematica = Kinematic()
    logger = LoggerRobo()
    
    # Inicia o Controlador de Movimento (divide as rotas em 100 passos)
    planeador = MoveManager(cinematica, passos_resolucao=100)
    
    motores = [robot.getDevice(f'motor{i}') for i in range(1, 6)]
    sensores = [robot.getDevice(f'position_sensor_{i}') for i in range(1, 6)]
    
    for sensor in sensores:
        sensor.enable(timestep)
        
    robot.step(timestep)
    
    alvo_desejado = [2.53, 0.0, 0.73] # Exemplo de ponto
    q_atual = [sensor.getValue() for sensor in sensores]
    
    # =========================================================================
    # GERAÇÃO DA TRAJETÓRIA (Escolha movj ou movl)
    # =========================================================================
    print("A gerar trajetória. Aguarde...")
    try:
        # GERAR MOVIMENTO LINEAR (Mude para planeador.movj para movimento curvo)
        trajetoria = planeador.movl(
            alvo_xyz=alvo_desejado, 
            q_atual=q_atual, 
            metodo='analitico'
        )
        print(f"Trajetória de {len(trajetoria)} pontos gerada com sucesso!")
        
    except ValueError as e:
        print(f"\n[FALHA FÍSICA]: {e}\n")
        return 
    
    # =========================================================================
    # EXECUÇÃO NO WEBOTS
    # =========================================================================
    passo_atual = 0
    total_passos = len(trajetoria)

    while robot.step(timestep) != -1:
        tempo_atual = robot.getTime()
        thetas_lidos = [sensor.getValue() for sensor in sensores]
        
        # 1. Alimenta o próximo ponto da trajetória aos motores
        if passo_atual < total_passos:
            comandos_q = trajetoria[passo_atual]
            for motor, angulo in zip(motores, comandos_q):
                motor.setPosition(angulo)
            passo_atual += 1
            
        # 2. Logs e Impressão
        _, pos_xyz_atual = cinematica.cinematica_direta(thetas_lidos)
        logger.log_step(tempo_atual, thetas_lidos, pos_xyz_atual, alvo_desejado)
        
        if tempo_atual % 1.0 < (timestep / 1000.0): 
            print(f"---> Posição Atual TCP: {[round(p, 3) for p in pos_xyz_atual]}")
            
        if passo_atual >= total_passos and math.dist(pos_xyz_atual, alvo_desejado) < 0.01:
             # Opcional: break ou carregar a próxima trajetória (se existisse)
             pass

if __name__ == "__main__":
    main()