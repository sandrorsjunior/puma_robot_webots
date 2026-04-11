"""
Planeador de Trajetórias (MOVJ e MOVL)
"""
import numpy as np

class MoveManager:
    def __init__(self, cinematica, passos_resolucao=100):
        """
        cinematica: a instância da nossa nova classe Kinematic
        passos_resolucao: em quantos 'frames' queremos dividir o movimento
        """
        self.cinematica = cinematica
        self.passos = passos_resolucao

    def movj(self, alvo_xyz, alvo_rpy, q_atual):
        """
        Interpolação no Espaço das Juntas.
        A ponta fará uma curva, mas os motores movem-se de forma constante e otimizada.
        """
        # 1. Calcula IK analiticamente apenas UMA VEZ para o destino
        q_alvo = self.cinematica.inverse_kinematics(alvo_xyz, alvo_rpy)
        
        # 2. Interpolação Linear das Juntas
        trajetoria = []
        for i in range(self.passos + 1):
            t = i / self.passos
            
            # Para cada junta, avança um bocadinho entre o q_atual e o q_alvo
            q_intermedio = [
                q_atual[j] + t * (q_alvo[j] - q_atual[j]) 
                for j in range(5)
            ]
            trajetoria.append(q_intermedio)
            
        return trajetoria

    def movl(self, alvo_xyz, alvo_rpy, q_atual):
        """
        Interpolação Cartesiana (TCP).
        A ponta fará uma linha reta rigorosa. Exige recálculo de IK ao longo do caminho.
        """
        # 1. Posição inicial da TCP via fk_tcp — consistente com a IK analítica.
        #    NÃO usar forward_kinematics() diretamente: a tabela DH tem d=L3 na junta 4
        #    mas a IK assume L3 como comprimento planar, causando um erro de vários metros.
        pos_atual = self.cinematica.fk_tcp(q_atual)
        print(f"[MOVL] Posição TCP inicial: {np.round(pos_atual, 4)}")

        trajetoria = []

        # 2. Interpolação da reta cartesiana XYZ
        for i in range(self.passos + 1):
            t = i / self.passos

            # Ponto XYZ a 't' % do caminho entre pos_atual e alvo_xyz
            pos_intermedia = [
                pos_atual[j] + t * (alvo_xyz[j] - pos_atual[j])
                for j in range(3)
            ]

            # 3. Resolve IK para este sub-ponto
            q_step = self.cinematica.inverse_kinematics(
                target_pos=pos_intermedia,
                target_rpy=alvo_rpy
            )

            trajetoria.append(q_step)

        return trajetoria