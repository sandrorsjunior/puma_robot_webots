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

    cinematica = Kinematic(L1=1.37, L2=0.95, L3=2.128, tool_displacement=0.43, elbow="down", right=True)
    logger = LoggerRobo()
    planeador = MoveManager(cinematica, passos_resolucao=100)
    gestor_robo = RBTManager(cinematica, planeador, logger=logger)
    
    
    planear_pick_and_place(
                            gestor_robo, 
                            fit_pos_target([2.43008, 0, 2.51569]), 
                            fit_pos_target([-2.43008, 0, 2.51569]), 
                            [0, np.radians(-90), 0], 
                            offset_z=0.7
                        )
    # 4. Iniciar a execução das tarefas agendadas
    gestor_robo.executar_pipeline()


if __name__ == "__main__":
    main()