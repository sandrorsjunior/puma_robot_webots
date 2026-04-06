"""
Controlador Principal
Define as dependências e o pipeline de tarefas do robô.
"""
from controllers.move.MoveManager import MoveManager
from controllers.kinematic.Kinematic import Kinematic
from controllers.kinematic.LoggerRobo import LoggerRobo
from controllers.RBTManager.RBTManager import RBTManager

def main():
    # 1. Instanciar as Dependências (Os 'Cérebros')
    cinematica = Kinematic()
    planeador = MoveManager(cinematica, passos_resolucao=80) # 80 frames por movimento
    logger = LoggerRobo(filename="./logs/teste_pipeline.csv")
    
    # 2. Inicializar o Gestor (Injeção das Dependências)
    gestor = RBTManager(
        cinematica=cinematica, 
        planeador=planeador, 
        logger=logger, 
        metodo='analitico' # Escolha aqui a estratégia ('analitico' ou 'numerico')
    )
    
    # 3. Construir o Pipeline de Trajetória (A Coreografia)
    # Por exemplo: O robô vai buscar uma peça acima, desce reto, e volta a subir em curva.
    
    # Ponto 1: Ir rápido em curva para cima da peça
    gestor.adicionar_movimento([3.12, 0.0, 0.59], tipo='MOVJ')
    
    # Ponto 2: Descer numa linha estritamente reta para agarrar a peça
    gestor.adicionar_movimento([3.12, -1.12, 0.59], tipo='MOVJ')
    
    # Ponto 3: Mover-se lateralmente na mesa (linha reta)
    gestor.adicionar_movimento([-3.12, 0.0, 0.59], tipo='MOVJ')
    
    # Ponto 4: Levantar a peça desenhando um arco otimizado (MOVJ)
    gestor.adicionar_movimento([3.12, 0.0, 0.59], tipo='MOVJ')
    
    # Ponto 5: Tentar um ponto difícil que ative a resolução de redundância
    gestor.adicionar_movimento([3.12, -1.12, 0.59], tipo='MOVL')

    # 4. Executar toda a sequência
    gestor.executar_pipeline()

if __name__ == "__main__":
    main()