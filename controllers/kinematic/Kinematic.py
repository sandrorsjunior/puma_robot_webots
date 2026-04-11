import numpy as np

class Kinematic:
    def __init__(self, L1=1.37, L2=0.95, L3=2.128, tool_displacement=0.43, elbow="up", right=True):
        # Tamanho dos elos (links) do robô ajustados para o URDF
        self.L1 = L1
        self.L2 = L2
        self.L3 = L3

        # Distância do centro do punho (motor5) até a ponta da ferramenta (vacuum gripper)
        self.tool_displacement = tool_displacement

        # Configurações de postura
        self.elbow = elbow
        self.right = right

        # Limites das juntas (em radianos)
        self.limites = [
            (-np.pi, np.pi),
            (-np.pi/2, (np.pi*7)/18),
            (-np.radians(135), np.radians(135)),
            (-np.pi, np.pi),
            (-np.pi/2, np.pi/2),
            (-np.pi, np.pi) 
        ]

        # lista de transformações homôgeneas
        self.THs = []

    # ==========================================
    # 1. MATRIZES DE ROTAÇÃO 3x3 (Apenas Orientação)
    # ==========================================
    @staticmethod
    def rot_x(q):
        return np.array([
            [1, 0, 0],
            [0, np.cos(q), -np.sin(q)],
            [0, np.sin(q),  np.cos(q)]
        ])

    @staticmethod
    def rot_y(q):
        return np.array([
            [ np.cos(q), 0, np.sin(q)],
            [ 0,         1, 0        ],
            [-np.sin(q), 0, np.cos(q)]
        ])

    @staticmethod
    def rot_z(q):
        return np.array([
            [np.cos(q), -np.sin(q), 0],
            [np.sin(q),  np.cos(q), 0],
            [0,          0,         1]
        ])

    # ==========================================
    # 2. FORWARD KINEMATICS
    # ==========================================
    @staticmethod
    def dh_matrix(theta, d, a, alpha):
        ct = np.cos(theta)
        st = np.sin(theta)
        ca = np.cos(alpha)
        sa = np.sin(alpha)

        T = np.array([
            [ct, -st*ca,  st*sa, a*ct],
            [st,  ct*ca, -ct*sa, a*st],
            [ 0,     sa,     ca,    d],
            [ 0,      0,      0,    1]
        ])

        return T

    def build_vector(self, vector, start):
        result = [0] * 5  # vetor fixo de 5 posições

        for i in range(len(vector)):
            if start + i < 5:
                result[start + i] = vector[i]

        return result

    def forward_kinematics(self, thetas, start):
        t1, t2, t3, t4, t5 = self.build_vector(thetas, start)

        # Aplicando a Tabela DH Clássica derivada do URDF
        # NOTA: variável local (não self.THs) para evitar estado mutável partilhado
        # entre chamadas aninhadas (ex: movl -> IK -> get_wrist_angles -> FK)
        THs = [
            Kinematic.dh_matrix(t1, self.L1, 0, -np.pi/2),                  # Junta 1
            Kinematic.dh_matrix(t2, 0, self.L2, 0),                         # Junta 2
            Kinematic.dh_matrix(t3 - np.pi/2, 0, 0, -np.pi/2),              # Junta 3 (offset -90°)
            Kinematic.dh_matrix(t4, self.L3, 0, np.pi/2),                   # Junta 4
            Kinematic.dh_matrix(t5 + np.pi/2, 0, self.tool_displacement, 0) # Junta 5 (offset +90°)
        ]

        T_f = np.eye(4)
        for T in THs[start : start + len(thetas)]:
            T_f = T_f @ T

        return T_f

    def extract_rotion_matrix(self, R):
        return R[:3, :3]

    # ==========================================
    # 3. CÁLCULOS PRELIMINARES DO PUNHO
    # ==========================================
    def calc_target_matrix(self, roll, pitch, yaw):
        """ Cria a Matriz de Orientação Desejada (Z-Y-X Euler) """
        return self.rot_z(yaw) @ self.rot_y(pitch) @ self.rot_x(roll)

    def get_wrist_center(self, target_pos, target_R):
        """ Calcula Oc = P - d6 * Z_tool """
        x_tool = target_R[:, 0]
        wrist_center = np.array(target_pos) - x_tool * self.tool_displacement
        return wrist_center

    def fk_tcp(self, q):
        """
        Calcula a posição da TCP de forma CONSISTENTE com a IK analítica.

        A tabela DH tem d=L3 na junta 4, mas a IK resolve geometricamente
        (L2 e L3 como comprimentos planares via cos/sin). Usar forward_kinematics()
        diretamente no movl introduz um erro de vários metros na posição inicial.

        Esta função usa a mesma geometria que a IK:
            wrist = [r*cos(t1), r*sin(t1), L1 + s]  com r,s do braço planar
            tcp   = wrist + R_tcp[:,0] * tool_displacement
        """
        t1, t2, t3 = q[0], q[1], q[2]

        # Wrist center geométrico — idêntico ao que get_theta_2/3 resolve
        r = self.L2 * np.cos(t2) + self.L3 * np.cos(t2 + t3)
        s = self.L2 * np.sin(t2) + self.L3 * np.sin(t2 + t3)
        wrist = np.array([r * np.cos(t1), r * np.sin(t1), self.L1 + s])

        # Orientação do TCP via DH completa (apenas a sub-matriz de rotação)
        T_full = self.forward_kinematics(q, 0)
        R_tcp = T_full[:3, :3]

        # TCP = wrist + R[:,0] * tool  (inverso exato de get_wrist_center)
        return wrist + R_tcp[:, 0] * self.tool_displacement

    # ==========================================
    # 4. CINEMÁTICA DE POSIÇÃO (Braço - Juntas 1, 2, 3)
    # ==========================================
    def get_theta_1(self, pos_c):
        if self.right:
            return np.arctan2(pos_c[1], pos_c[0])
        else:
            return np.arctan2(pos_c[1], pos_c[0]) + np.pi

    def get_theta_3(self, pos_c):
        r_sq = pos_c[0]**2 + pos_c[1]**2
        s = pos_c[2] - self.L1

        D = (r_sq + s**2 - self.L2**2 - self.L3**2) / (2 * self.L2 * self.L3)
        D = np.clip(D, -1.0, 1.0)

        if self.elbow == "up":
            return np.arctan2(np.sqrt(1 - D**2), D)
        else:
            return np.arctan2(-np.sqrt(1 - D**2), D)

    def get_theta_2(self, pos_c, theta_3):
        r = np.sqrt(pos_c[0]**2 + pos_c[1]**2)
        s = pos_c[2] - self.L1

        beta = np.arctan2(s, r)
        alpha = np.arctan2(self.L3 * np.sin(theta_3), self.L2 + self.L3 * np.cos(theta_3))

        return beta - alpha

    # ==========================================
    # 5. CINEMÁTICA DE ORIENTAÇÃO (Punho - Juntas 4, 5)
    # ==========================================
    def get_wrist_angles(self, R, thetas, target_rpy):
        # 1. Calcula a matriz de transformação da Base até a Junta 3
        T_3_0 = self.forward_kinematics(thetas, 0)
        T_3_0_R = self.extract_rotion_matrix(T_3_0)
        
        # 2. Extrai o eixo X alvo (vetor de aproximação da ferramenta)
        target_X_axis = R[:, 0]
        
        # 3. Projeta o eixo X alvo para o referencial da Junta 3
        V = np.transpose(T_3_0_R) @ target_X_axis
        Vx, Vy, Vz = V[0], V[1], V[2]

        # 4. Solução trigonométrica para J4 e J5
        Vz = np.clip(Vz, -1.0, 1.0)
        theta5 = np.arccos(Vz) 

        # Extrai q4 lidando com a singularidade (braço esticado)
        if np.abs(np.sin(theta5)) > 1e-6:
            theta4 = np.arctan2(-Vy, -Vx)
        else:
            theta4 = 0.0

        return theta4, theta5

    # ==========================================
    # 6. SOLVER PRINCIPAL (O Cérebro)
    # ==========================================
    def inverse_kinematics(self, target_pos, target_rpy):
        """
        Recebe a posição [X, Y, Z] e a orientação [Roll, Pitch, Yaw]
        e devolve todos os 5 ângulos em radianos.
        """
        # 1. Pega a Matriz R Desejada
        R_desejada = self.calc_target_matrix(*target_rpy)

        # 2. Descobre o centro do punho
        pos_c = self.get_wrist_center(target_pos, R_desejada)

        # 3. Calcula o Braço (T1, T2, T3)
        t1 = self.get_theta_1(pos_c)
        t3 = self.get_theta_3(pos_c)
        t2 = self.get_theta_2(pos_c, t3)

        # 4. Calcula o Punho (T4, T5)
        t4, t5 = self.get_wrist_angles(R_desejada, [t1, t2, t3], target_rpy)

        # Retorna o vetor final de juntas
        return np.array([t1, t2, t3, t4, t5])