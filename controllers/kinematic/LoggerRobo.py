import csv
class LoggerRobo:
    def __init__(self, filename="log_movimentacao_robo.csv"):
        self.filename = filename
        self.header_escrito = False

    def log_step(self, tempo, thetas_atuais, posicao_atual, alvo_xyz):
        modo = 'a' if self.header_escrito else 'w'
        with open(self.filename, mode=modo, newline='') as file:
            writer = csv.writer(file)
            if not self.header_escrito:
                writer.writerow(['Tempo(s)', 'q1', 'q2', 'q3', 'q4', 'q5', 
                                 'Pos_X', 'Pos_Y', 'Pos_Z', 'Alvo_X', 'Alvo_Y', 'Alvo_Z'])
                self.header_escrito = True
            linha = [f"{tempo:.3f}"]
            linha.extend([f"{q:.4f}" for q in thetas_atuais])
            linha.extend([f"{p:.4f}" for p in posicao_atual])
            linha.extend([f"{a:.4f}" for a in alvo_xyz])
            writer.writerow(linha)