def planear_pick_and_place(gestor_robo, pos_pick, pos_place, orientacao_rpy, offset_z=0.5):
    """
    Adiciona a sequência clássica de movimentos Pick and Place ao pipeline do robô.
    
    :param gestor_robo: A instância da sua classe RBTManager
    :param pos_pick: Coordenadas [X, Y, Z] de onde o objeto está
    :param pos_place: Coordenadas [X, Y, Z] de onde o objeto deve ser deixado
    :param orientacao_rpy: Orientação da ferramenta em [Roll, Pitch, Yaw]
    :param offset_z: Altura de segurança acima do objeto para evitar colisões horizontais
    """
    print("\n[Tarefa] A planear sequência de Pick and Place...")

    # 1. Calcula os pontos de aproximação (segurança) somando o offset_z à coordenada Z
    pick_approach = [pos_pick[0], pos_pick[1], pos_pick[2] + offset_z]
    place_approach = [pos_place[0], pos_place[1], pos_place[2] + offset_z]

   
    gestor_robo.adicionar_movimento(pick_approach, orientacao_rpy, tipo='MOVJ')

    gestor_robo.adicionar_movimento(pos_pick, orientacao_rpy, tipo='MOVL')

    gestor_robo.adicionar_movimento(pick_approach, orientacao_rpy, tipo='MOVL')

    gestor_robo.adicionar_movimento(place_approach, orientacao_rpy, tipo='MOVJ')

    gestor_robo.adicionar_movimento(pos_place, orientacao_rpy, tipo='MOVL')

    gestor_robo.adicionar_movimento(place_approach, orientacao_rpy, tipo='MOVL')

    print("[Tarefa] Sequência Pick and Place adicionada ao Pipeline com sucesso.\n")

    gestor_robo.adicionar_movimento(pick_approach, orientacao_rpy, tipo='MOVJ')

    gestor_robo.adicionar_movimento(pos_pick, orientacao_rpy, tipo='MOVL')

    gestor_robo.adicionar_movimento(pick_approach, orientacao_rpy, tipo='MOVL')

    gestor_robo.adicionar_movimento(place_approach, orientacao_rpy, tipo='MOVJ')

    gestor_robo.adicionar_movimento(pos_place, orientacao_rpy, tipo='MOVL')

    gestor_robo.adicionar_movimento(place_approach, orientacao_rpy, tipo='MOVL')