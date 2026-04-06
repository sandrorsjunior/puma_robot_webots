"""
Controlador Webots - Cinemática Unificada (Analítica + Numérica Jacobiana)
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
        self.L3_x = 2.128           
        self.L_tool = 0.43          
        
        # Geometria equivalente
        self.L2 = math.hypot(self.L2_x, self.L2_z)
        self.beta2 = math.atan2(self.L2_z, self.L2_x)
        self.L3_total = self.L3_x + self.L_tool

        # Limites físicos
        self.limites = [
            (-np.pi, np.pi),                     
            (-np.pi/2, (np.pi*7)/18),            
            (-np.deg2rad(135), np.deg2rad(135)), 
            (-np.pi, np.pi),                     
            (-np.pi/2, np.pi/2)                  
        ]

    # --- MATRIZES DE TRANSFORMAÇÃO ---
    def rot_x(self, q): return np.array([[1, 0, 0, 0], [0, np.cos(q), -np.sin(q), 0], [0, np.sin(q), np.cos(q), 0], [0, 0, 0, 1]])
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
        for q, (lim_inf, lim_sup) in zip(juntas, self.limites):
            if q < lim_inf or q > lim_sup:
                return False
        return True

    # =====================================================================
    # ESTRATÉGIA 1: CINEMÁTICA ANALÍTICA (Com Fuga de Redundância)
    # =====================================================================
    def _calcular_geometria_2d(self, q1, R, Z, L_braco, theta_p, cotovelo_cima, q5_zero):
        d = math.hypot(R, Z)
        if d > (self.L2 + L_braco) or d < abs(self.L2 - L_braco): return None
            
        cos_theta_e = max(min((d**2 - self.L2**2 - L_braco**2) / (2 * self.L2 * L_braco), 1.0), -1.0)
        theta_e = math.acos(cos_theta_e) if cotovelo_cima else -math.acos(cos_theta_e)
            
        alfa = math.atan2(Z, R)
        phi = math.atan2(L_braco * math.sin(theta_e), self.L2 + L_braco * math.cos(theta_e))
        
        q2 = self.beta2 - (alfa - phi)
        q3 = -theta_e - self.beta2
        q5 = 0.0 if q5_zero else -theta_p - q2 - q3
            
        return [self.normalizar_angulo(q) for q in [q1, q2, q3, 0.0, q5]]

    def cinematica_inversa_analitica(self, alvo_xyz, cotovelo_para_cima=True):
        x, y, z = alvo_xyz
        q1 = math.atan2(y, x)
        r = math.hypot(x, y)
        z_rel = z - self.L1_z

        solucao_reta = self._calcular_geometria_2d(q1, r, z_rel, self.L3_total, 0.0, cotovelo_para_cima, True)
        if solucao_reta and self._verificar_limites(solucao_reta):
            return solucao_reta

        print("[Analítico] Ajustando redundância (ângulo de ataque) para fugir aos limites...")
        for ang_graus in sorted(range(-180, 180, 5), key=abs):
            theta_p = math.radians(ang_graus) 
            R_pulso = r - self.L_tool * math.cos(theta_p)
            Z_pulso = z_rel - self.L_tool * math.sin(theta_p)
            
            sol = self._calcular_geometria_2d(q1, R_pulso, Z_pulso, self.L3_x, theta_p, cotovelo_para_cima, False)
            if sol and self._verificar_limites(sol): return sol
                
            sol_inv = self._calcular_geometria_2d(q1, R_pulso, Z_pulso, self.L3_x, theta_p, not cotovelo_para_cima, False)
            if sol_inv and self._verificar_limites(sol_inv): return sol_inv

        raise ValueError("Alvo inalcançável fisicamente pelo método Analítico.")

    # =====================================================================
    # ESTRATÉGIA 2: CINEMÁTICA NUMÉRICA (Jacobiano Pseudo-Inverso)
    # =====================================================================
    def cinematica_inversa_numerica(self, alvo_xyz, q_inicial, max_iter=200, tol=1e-3):
        q = np.array(q_inicial, dtype=float)
        alvo = np.array(alvo_xyz)
        
        for _ in range(max_iter):
            _, pos_atual = self.cinematica_direta(q)
            erro = alvo - pos_atual
            
            if np.linalg.norm(erro) < tol:
                break
                
            J = np.zeros((3, 5))
            delta = 1e-4
            for i in range(5):
                q_temp = q.copy()
                q_temp[i] += delta
                _, pos_delta = self.cinematica_direta(q_temp)
                J[:, i] = (pos_delta - pos_atual) / delta
                
            # Damped Least Squares
            J_pinv = J.T @ np.linalg.inv(J @ J.T + 0.01 * np.eye(3))
            q += J_pinv @ erro

        q_final = [self.normalizar_angulo(ang) for ang in q]
        
        if not self._verificar_limites(q_final):
            print("[Numérico] Aviso: O Jacobiano encontrou uma solução, mas ela ultrapassa os limites físicos!")
            # Retorna na mesma, mas o utilizador fica avisado.
            
        return q_final

    # =====================================================================
    # SELETOR DE ESTRATÉGIA CENTRAL
    # =====================================================================
    def resolver_cinematica(self, alvo_xyz, q_atual=None, metodo='analitico', cotovelo_para_cima=True):
        """
        Ponto de entrada unificado. 
        metodo: 'analitico' (rápido, lida ativamente com limites) ou 'numerico' (Jacobiano iterativo).
        """
        if metodo == 'analitico':
            return self.cinematica_inversa_analitica(alvo_xyz, cotovelo_para_cima)
        elif metodo == 'numerico':
            if q_atual is None:
                q_atual = [0.0, 0.0, 0.0, 0.0, 0.0]
            return self.cinematica_inversa_numerica(alvo_xyz, q_atual)
        else:
            raise ValueError("Método desconhecido! Escolha 'analitico' ou 'numerico'.")