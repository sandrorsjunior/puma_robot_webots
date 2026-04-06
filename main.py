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
    
    # Um alvo baixo que forçaria o motor2 (q2) a ultrapassar os 70° se estivesse reto
    alvo_desejado = [2.53, 0.0, 0.73]
    
    try:
        # Chama a nova função Inteligente
        q_alvo = cinematica.cinematica_inversa_inteligente(alvo_desejado, cotovelo_para_cima=True)
        print(f"Comandos enviados para os motores (graus): {[round(math.degrees(q), 1) for q in q_alvo]}")
        
        for motor, angulo in zip(motores, q_alvo):
            motor.setPosition(angulo)
            
    except ValueError as e:
        print(f"\n[FALHA FÍSICA ESTRUTURAL]: {e}\n")
        return 
    
    while robot.step(timestep) != -1:
        tempo_atual = robot.getTime()
        thetas_lidos = [sensor.getValue() for sensor in sensores]
        _, pos_xyz_atual = cinematica.cinematica_direta(thetas_lidos)
        print("---> ")
        print(pos_xyz_atual)
        
        logger.log_step(tempo_atual, thetas_lidos, pos_xyz_atual, alvo_desejado)


if __name__ == "__main__":
    main()
