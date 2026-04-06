"""
Controlador Webots - Cinemática Analítica com Fuga de Singularidade e Limites
"""

from controller import Robot
import numpy as np
import math



class Kinematic:
    def __init__(self):
        # Parâmetros extraídos diretamente do URDF
        self.L1_z = 1.37
        self.L2_x = 0.81435
        self.L2_z = 0.48921
        self.L3_x = 2.128           # Comprimento entre motor3 e motor5
        self.L_tool = 0.43          # Comprimento do efetuador (motor5 até a ponta)
        
        # Geometria equivalente
        self.L2 = math.hypot(self.L2_x, self.L2_z)
        self.beta2 = math.atan2(self.L2_z, self.L2_x)
        
        # L3_total é usado quando a ferramenta está reta (q5 = 0)
        self.L3_total = self.L3_x + self.L_tool

        # Limites das Juntas atualizados com o seu requisito de q2 (70 graus)
        self.limites = [
            (-np.pi, np.pi),                     # q1: -180 a +180 graus
            (-np.pi/2, (np.pi*7)/18),            # q2: -90 a +70 graus (Ombro restrito)
            (-np.deg2rad(135), np.deg2rad(135)), # q3: -135 a +135 graus (Cotovelo)
            (-np.pi, np.pi),                     # q4: Pulso Roll
            (-np.pi/2, np.pi/2)                  # q5: Pulso Pitch
        ]

    # --- MATRIZES PARA CINEMÁTICA DIRETA ---
    def rot_x(self, q): 
        return np.array(
            [[1, 0, 0, 0], 
             [0, np.cos(q), -np.sin(q), 0], 
             [0, np.sin(q), np.cos(q), 0], 
             [0, 0, 0, 1]]
             )
    def rot_y(self, q): return np.array([[np.cos(q), 0, np.sin(q), 0], [0, 1, 0, 0], [-np.sin(q), 0, np.cos(q), 0], [0, 0, 0, 1]])
    def rot_z(self, q): return np.array([[np.cos(q), -np.sin(q), 0, 0], [np.sin(q), np.cos(q), 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]])
    def trans(self, x, y, z): return np.array([[1, 0, 0, x], [0, 1, 0, y], [0, 0, 1, z], [0, 0, 0, 1]])

    def cinematica_direta(self, thetas):
        q1, q2, q3, q4, q5 = thetas
        T01 = self.rot_z(q1) @ self.trans(0, 0, self.L1_z)
        T12 = self.rot_y(q2) @ self.trans(self.L2_x, 0, self.L2_z)
        T23 = self.rot_y(q3) @ self.trans(0, 0, 0)
        T34 = self.rot_x(q4) @ self.trans(self.L3_x, 0, 0)
        T45 = self.rot_y(q5) @ self.trans(self.L_tool, 0, 0)
        T_final = T01 @ T12 @ T23 @ T34 @ T45
        return T_final, T_final[0:3, 3]

    def normalizar_angulo(self, angulo):
        return (angulo + np.pi) % (2 * np.pi) - np.pi

    def _verificar_limites(self, juntas):
        """Verifica se os ângulos propostos estão dentro dos limites físicos definidos."""
        for q, (lim_inf, lim_sup) in zip(juntas, self.limites):
            if q < lim_inf or q > lim_sup:
                return False
        return True

    def _calcular_geometria_2d(self, q1, R, Z, L_braco, theta_p, cotovelo_cima, q5_zero):
        """Método auxiliar que resolve o triângulo analítico dado um ponto Alvo e um Comprimento final."""
        d = math.hypot(R, Z)
        
        # Verifica se o alvo virtual é alcançável
        if d > (self.L2 + L_braco) or d < abs(self.L2 - L_braco):
            return None
            
        cos_theta_e = (d**2 - self.L2**2 - L_braco**2) / (2 * self.L2 * L_braco)
        cos_theta_e = max(min(cos_theta_e, 1.0), -1.0)
        theta_e = math.acos(cos_theta_e)
        
        if not cotovelo_cima:
            theta_e = -theta_e
            
        alfa = math.atan2(Z, R)
        phi = math.atan2(L_braco * math.sin(theta_e), self.L2 + L_braco * math.cos(theta_e))
        
        gamma2 = alfa - phi
        q2 = self.beta2 - gamma2
        q3 = -theta_e - self.beta2
        
        # Se for a tentativa reta, q5 é zerado. Caso contrário, calcula-se o q5 necessário.
        if q5_zero:
            q5 = 0.0
        else:
            # theta_p é a orientação absoluta da ferramenta em relação ao horizonte.
            # Baseado na cinemática, o ângulo absoluto do motor 3 é (-q2 - q3).
            q5 = -theta_p - q2 - q3
            
        juntas = [
            self.normalizar_angulo(q1),
            self.normalizar_angulo(q2),
            self.normalizar_angulo(q3),
            0.0, # q4 sempre 0 para atingir ponto cartesiano simples
            self.normalizar_angulo(q5)
        ]
        return juntas

    def cinematica_inversa_inteligente(self, alvo_xyz, cotovelo_para_cima=True):
        """
        Calcula a Cinemática Inversa. Se os limites forem atingidos, 
        busca um novo ângulo de ataque modificando o pulso (q5).
        """
        x, y, z = alvo_xyz
        q1 = math.atan2(y, x)
        r = math.hypot(x, y)
        z_rel = z - self.L1_z

        # =====================================================================
        # TENTATIVA 1: O braço esticado (q5 = 0), ferramenta reta.
        # =====================================================================
        solucao_reta = self._calcular_geometria_2d(q1, r, z_rel, self.L3_total, 0.0, cotovelo_para_cima, True)
        
        if solucao_reta is not None and self._verificar_limites(solucao_reta):
            print("Solução Reta encontrada (q5 = 0) sem violar os limites.")
            return solucao_reta

        print("Aviso: Solução reta falhou ou estourou os limites do motor. Iniciando varredura de ângulo de ataque...")

        # =====================================================================
        # TENTATIVA 2: Busca por ângulo de ataque para fugir da limitação.
        # =====================================================================
        # Ordenamos os ângulos de busca partindo de 0 graus e abrindo para os lados.
        # Vai testar: 0, 5, -5, 10, -10, 15, -15... até 180 graus.
        passos_graus = sorted(range(-180, 180, 5), key=lambda ang: abs(ang))
        
        for ang_graus in passos_graus:
            theta_p = math.radians(ang_graus) # Ângulo absoluto de inclinação desejado para a ferramenta
            
            # Subtraindo o vetor do efetuador, encontramos onde o Motor 5 deve estar:
            R_pulso = r - self.L_tool * math.cos(theta_p)
            Z_pulso = z_rel - self.L_tool * math.sin(theta_p)
            
            # Resolve os elos L2 e L3_x para alcançar a nova posição do pulso (Motor 5)
            # Tenta postura original
            solucao = self._calcular_geometria_2d(q1, R_pulso, Z_pulso, self.L3_x, theta_p, cotovelo_para_cima, False)
            if solucao and self._verificar_limites(solucao):
                print(f"Solução alternativa encontrada inclinando a ferramenta em {ang_graus}°!")
                return solucao
                
            # Opcional: tentar inverter o cotovelo se a primeira postura falhar
            solucao_inv = self._calcular_geometria_2d(q1, R_pulso, Z_pulso, self.L3_x, theta_p, not cotovelo_para_cima, False)
            if solucao_inv and self._verificar_limites(solucao_inv):
                print(f"Solução alternativa encontrada inclinando a ferramenta em {ang_graus}° (Cotovelo invertido)!")
                return solucao_inv

        raise ValueError(f"Alvo totalmente inalcançável! Os limites de junta ({np.degrees(self.limites[1][1]):.1f}° no q2) impedem de chegar em {alvo_xyz} mesmo alterando a posição do pulso.")



