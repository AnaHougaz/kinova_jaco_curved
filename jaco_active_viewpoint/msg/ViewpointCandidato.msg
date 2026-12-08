std_msgs/Header header
string objeto_id
geometry_msgs/PoseStamped camera_pose # Pose desejada da câmera (optical frame) apontando para o objeto
geometry_msgs/Point alvo # Centroide do objeto observado
float32 azimute_rad
float32 elevacao_rad
float32 score # Qualidade normalizada [0.0, 1.0]
string motivo # "score_grasp_baixo", "sem_grasp", "exploracao"
