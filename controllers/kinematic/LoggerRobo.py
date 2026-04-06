import csv
import os
import math

class LoggerRobo:
    def __init__(self, filename="./logs/log_movimentacao_robo.csv"):
        self.filename = filename
        self.header_escrito = False
        
        # Garante de forma inteligente que a pasta "./logs" existe antes de guardar
        diretorio = os.path.dirname(self.filename)
        if diretorio:
            os.makedirs(diretorio, exist_ok=True)

    def log_step(self, tempo, thetas_atuais, posicao_atual, alvo_xyz):
        modo = 'a' if self.header_escrito else 'w'
        
        # O Logger agora calcula a distância (erro) para facilitar a análise de dados
        erro_distancia = math.dist(posicao_atual, alvo_xyz)
        
        with open(self.filename, mode=modo, newline='') as file:
            writer = csv.writer(file)
            
            if not self.header_escrito:
                # Adicionada a coluna "Erro_Distancia"
                writer.writerow(['Tempo(s)', 'q1', 'q2', 'q3', 'q4', 'q5', 
                                 'Pos_X', 'Pos_Y', 'Pos_Z', 'Alvo_X', 'Alvo_Y', 'Alvo_Z', 'Erro_Distancia'])
                self.header_escrito = True
                
            linha = [f"{tempo:.3f}"]
            linha.extend([f"{q:.4f}" for q in thetas_atuais])
            linha.extend([f"{p:.4f}" for p in posicao_atual])
            linha.extend([f"{a:.4f}" for a in alvo_xyz])
            linha.append(f"{erro_distancia:.4f}")
            
            writer.writerow(linha)