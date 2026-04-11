from controller import Robot
import math


from controllers.kinematic.Kinematic_v2 import Kinematic
from controllers.kinematic.LoggerRobo import LoggerRobo
import numpy as np


def main():
    robot = Robot()
    timestep = int(robot.getBasicTimeStep())
    cinematica = Kinematic(L1=1.37, L2=0.95, L3=2.128, tool_displacement=0.43, elbow="down", right=True)
    logger = LoggerRobo()
    
    motores = [robot.getDevice(f'motor{i}') for i in range(1, 6)]
    sensores = [robot.getDevice(f'position_sensor_{i}') for i in range(1, 6)]
    
    for sensor in sensores:
        sensor.enable(timestep)
        
    robot.step(timestep)
    
    
    alvo_xyz = [-1.40992, 0, 2.91569]
    offset_z = 2
    alvo_xyz[2] = alvo_xyz[2] - offset_z
    
    # Qual orientação a ferramenta deve ter? (Roll, Pitch, Yaw) em radianos
    alvo_rpy = [0, np.radians(0), 0] 
    
    try:
        # Chama a nova função Inteligente
        q_alvo = cinematica.inverse_kinematics(alvo_xyz, alvo_rpy)
        print(f"Comandos enviados para os motores (graus): {[round(math.degrees(q), 1) for q in q_alvo]}")
        
        for motor, angulo in zip(motores, q_alvo):
            motor.setPosition(angulo)
            
    except ValueError as e:
        print(f"\n[FALHA FÍSICA ESTRUTURAL]: {e}\n")
        return 
    
    while robot.step(timestep) != -1:
        tempo_atual = robot.getTime()
        thetas_lidos = [sensor.getValue() for sensor in sensores]

        


if __name__ == "__main__":
    main()
