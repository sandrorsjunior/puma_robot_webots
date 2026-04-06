from controller import Robot
import math

from controllers.kinematic.Kinematic import Kinematic
from controllers.kinematic.LoggerRobo import LoggerRobo

def main():
    robot = Robot()
    timestep = int(robot.getBasicTimeStep())
    cinematica = Kinematic()
    logger = LoggerRobo()
    
    motores = [robot.getDevice(f'motor{i}') for i in range(1, 6)]
    sensores = [robot.getDevice(f'position_sensor_{i}') for i in range(1, 6)]
    
    for sensor in sensores:
        sensor.enable(timestep)
        
    robot.step(timestep)
    
    alvo_desejado = [2.53, 0.0, 0.73]
    q_atual = [sensor.getValue() for sensor in sensores]
    
    # =========================================================================
    # OPÇÃO DE ESTRATÉGIA: Mude 'metodo' para 'analitico' ou 'numerico'
    # =========================================================================
    try:
        q_alvo = cinematica.resolver_cinematica(
            alvo_xyz=alvo_desejado, 
            q_atual=q_atual, 
            metodo='numerico',    # <--- A sua escolha é feita aqui!
            cotovelo_para_cima=True
        )
        print(f"Comandos enviados para os motores (graus): {[round(math.degrees(q), 1) for q in q_alvo]}")
        
        for motor, angulo in zip(motores, q_alvo):
            motor.setPosition(angulo)
            
    except ValueError as e:
        print(f"\n[FALHA FÍSICA]: {e}\n")
        return 
    
    while robot.step(timestep) != -1:
        tempo_atual = robot.getTime()
        thetas_lidos = [sensor.getValue() for sensor in sensores]
        
        _, pos_xyz_atual = cinematica.cinematica_direta(thetas_lidos)
        
        if tempo_atual % 1.0 < (timestep / 1000.0): # Imprime a cada 1 segundo
            print(f"---> Posição Atual: {[round(p, 3) for p in pos_xyz_atual]}")
        
        logger.log_step(tempo_atual, thetas_lidos, pos_xyz_atual, alvo_desejado)

if __name__ == "__main__":
    main()