std_msgs/Header header
string objeto_id
string classe
string tipo_abordagem # "top_down" ou "side_grasp"
geometry_msgs/PoseStamped pre_grasp_pose
geometry_msgs/PoseStamped grasp_pose
geometry_msgs/PoseStamped retreat_pose
float32 abertura_garra # largura estimada em metros (0.0 a 0.085)
float32 score # qualidade normalizada [0.0, 1.0]
