import math
import numpy as np

from controllers.kinematic.Kinematic import Kinematic
from controllers.kinematic.LoggerRobo import LoggerRobo

# Adapte os imports consoante o local onde os seus ficheiros MoveManager e RBTManager estão guardados
from controllers.move.MoveManager import MoveManager
from controllers.RBTManager.RBTManager import RBTManager

from tasks.pick_place import planear_pick_and_place




def fit_pos_target(alvo_xyz, x_z_offset=0, y_offset=0, z_offset=2):
    alvo_xyz[2] = alvo_xyz[2] - z_offset
    return alvo_xyz

def fit_rot_target(alvo_rpy, x_z_offset=0, y_offset=0, z_offset=0):
    return alvo_rpy


def main():
    # 1. Configurar os Módulos Core
    # A Kinematic guarda as preferências estruturais agora (elbow="down", right=True)
    cinematica = Kinematic(L1=1.37, L2=0.95, L3=2.128, tool_displacement=0.43, elbow="down", right=True)
    logger = LoggerRobo()
    
    # Injetamos a cinemática no MoveManager
    planeador = MoveManager(cinematica, passos_resolucao=100)
    
    # O RBTManager cria e administra a instância do Robot() do Webots
    gestor_robo = RBTManager(cinematica, planeador, logger=logger)
    
    
    # 3. Adicionar movimento ao Pipeline
    # Tente alternar entre 'MOVJ' e 'MOVL' para ver a diferença
    #gestor_robo.adicionar_movimento(
    #                                fit_pos_target([2.43008, 0, 1.41569]), 
    #                                fit_rot_target([0, np.radians(0), 0] ), 
    #                                tipo='MOVJ'
    #                                )
    
    #gestor_robo.adicionar_movimento(
    #                                fit_pos_target([-2.43008, 0, 1.41569]), 
    #                                fit_rot_target([0, np.radians(0), 0] ), 
    #                                tipo='MOVJ'
    #                                )
    
    # Pode adicionar mais pontos ao pipeline aqui se quiser:
    # gestor_robo.adicionar_movimento([0, 1, 1.5], alvo_rpy, tipo='MOVL')
    planear_pick_and_place(
                            gestor_robo, 
                            fit_pos_target([2.43008, 0, 1.41569]), 
                            fit_pos_target([-2.43008, 0, 1.41569]), 
                            [0, np.radians(-90), 0], 
                            offset_z=0.7
                        )
    # 4. Iniciar a execução das tarefas agendadas
    gestor_robo.executar_pipeline()


if __name__ == "__main__":
    main()