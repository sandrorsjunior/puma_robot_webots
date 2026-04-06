"""
Planeador de Trajetórias (MOVJ e MOVL)
"""
import numpy as np

class MoveManager:
    def __init__(self, cinematica, passos_resolucao=100):
        """
        cinematica: a instância da nossa classe Kinematic
        passos_resolucao: em quantos 'frames' queremos dividir o movimento
        """
        self.cinematica = cinematica
        self.passos = passos_resolucao

    def movj(self, alvo_xyz, q_atual, metodo='numerico', cotovelo_cima=True):
        """
        Interpolação no Espaço das Juntas.
        A ponta fará uma curva, mas os motores movem-se de forma constante e otimizada.
        """
        # 1. Calcula IK apenas UMA VEZ para o destino
        q_alvo = self.cinematica.resolver_cinematica(
            alvo_xyz, q_atual, metodo=metodo, cotovelo_para_cima=cotovelo_cima, angulo_ataque=-45.0
        )
        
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

    def movl(self, alvo_xyz, q_atual, metodo='numerico', cotovelo_cima=True):
        """
        Interpolação Cartesiana (TCP).
        A ponta fará uma linha reta rigorosa. Exige recálculo de IK constante.
        """
        # 1. Descobre as coordenadas XYZ iniciais (Onde está o robô agora?)
        _, pos_atual = self.cinematica.cinematica_direta(q_atual)
        
        trajetoria = []
        # 'q_semente' garante que o cálculo IK seguinte não "salta" de cotovelo-cima para baixo
        q_semente = q_atual.copy() 
        
        # 2. Interpolação da reta cartesiana XYZ
        for i in range(self.passos + 1):
            t = i / self.passos
            
            # Descobre o ponto XYZ a 't' % do caminho
            pos_intermedia = [
                pos_atual[j] + t * (alvo_xyz[j] - pos_atual[j]) 
                for j in range(3)
            ]
            
            # 3. Resolve IK para este sub-ponto, usando a posição anterior como semente
            q_step = self.cinematica.resolver_cinematica(
                alvo_xyz=pos_intermedia, 
                q_atual=q_semente, 
                metodo=metodo, 
                cotovelo_para_cima=cotovelo_cima
            )
            
            trajetoria.append(q_step)
            q_semente = q_step # Atualiza a semente para o próximo milímetro
            
        return trajetoria