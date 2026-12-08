# Contratos de Integração do Sistema (Fases 1 a 6)

Este documento define as interfaces imutáveis entre os pacotes `jaco_sim`, `jaco_perception`, `jaco_grasp`, `jaco_active_viewpoint` e `jaco_execution`. Qualquer alteração exige atualização sincronizada nos pacotes consumidores.

---

## 1. Convenções Gerais

* **Unidades:** SI estrito — distâncias em metros (`m`), ângulos em radianos (`rad`), tempo em segundos (`s`), massa em quilogramas (`kg`).
* **Tempo de simulação:** Em Gazebo, `/use_sim_time` DEVE ser `true` em todos os nós antes de iniciar listeners TF ou MoveIt. Em `sim_fake.launch` e no robô real, `/use_sim_time` é `false`.
* **Quatérnios:** Ordem `(x, y, z, w)` em ROS (`geometry_msgs/Quaternion`), sempre normalizados (`||q|| = 1`).
* **Pose HOME validada (juntas):** `[3.14, 2.9, 1.3, -2.07, 1.4, 0.0]`.
* **Segurança de movimento:** Velocidade e aceleração limitadas a `<= 0.1` por padrão. Nenhum script executa movimentos quando o driver físico (`/j2n6s300_driver/out/joint_state`) está ativo sem a flag explícita `--real` seguida da confirmação interativa `"CONFIRMO"`.

---

## 2. Árvore de Frames (TF2)

| Frame | Pai | Origem / Convenção |
| :--- | :--- | :--- |
| `world` | — (raiz) | Frame de planejamento do MoveIt e origem do `lab_layout.yaml`. Z para cima. |
| `j2n6s300_link_base` | `world` | Base física do manipulador montada sobre `mesa_robo`. |
| `j2n6s300_end_effector` | cadeia cinemática | Ponto de referência do efetuador (MoveIt grupo `"arm"`). |
| `camera_link` | `j2n6s300_end_effector` | Frame físico da RealSense no punho (Gazebo: X frente, Y esquerda, Z cima). |
| `camera_color_optical_frame` | `camera_link` | Frame óptico OpenCV (Z frente, X direita, Y baixo). Rotação fixa `R_link_opt = [[0,0,1],[-1,0,0],[0,-1,0]]`. |
| `camera_depth_optical_frame` | `camera_link` | Coincidente com `camera_color_optical_frame` na RealSense simulada alinhada. |

---

## 3. Tópicos e Serviços ROS

| Tópico / Serviço | Tipo | Produtor | Consumidores |
| :--- | :--- | :--- | :--- |
| `/joint_states` | `sensor_msgs/JointState` | Gazebo / `joint_state_publisher` | `robot_state_publisher`, MoveIt |
| `/j2n6s300_driver/out/joint_state` | `sensor_msgs/JointState` | `kinova_driver` (robô real) | MoveIt (real) e trava de segurança |
| `/camera/color/image_raw` | `sensor_msgs/Image` | Gazebo / RealSense | `coleta_poses_calibracao.py`, `detector_objetos_rgbd.py` |
| `/camera/color/camera_info` | `sensor_msgs/CameraInfo` | Gazebo / RealSense | `coleta_poses_calibracao.py`, `detector_objetos_rgbd.py` |
| `/camera/depth/image_raw` | `sensor_msgs/Image` (`16UC1` mm ou `32FC1` m) | Gazebo (na RealSense real usar `/camera/aligned_depth_to_color/image_raw`) | `detector_objetos_rgbd.py` |
| `/jaco_perception/objeto_detectado` | `jaco_perception/ObjetoDetectado` | `detector_objetos_rgbd.py` | `grasp_estimator_node.py`, `active_viewpoint_node.py` |
| `/jaco_perception/markers` | `visualization_msgs/MarkerArray` | `detector_objetos_rgbd.py` | RViz |
| `/jaco_grasp/melhor_grasp` | `jaco_grasp/GraspCandidato` | `grasp_estimator_node.py` | `active_viewpoint_node.py`, `grasp_executor_node.py` |
| `/jaco_grasp/markers` | `visualization_msgs/MarkerArray` | `grasp_estimator_node.py` | RViz |
| `/jaco_active_viewpoint/proximo_viewpoint` | `jaco_active_viewpoint/ViewpointCandidato` | `active_viewpoint_node.py` | `grasp_executor_node.py` |
| `/jaco_active_viewpoint/markers` | `visualization_msgs/MarkerArray` | `active_viewpoint_node.py` | RViz |
| `/jaco_execution/estado` | `std_msgs/String` | `grasp_executor_node.py` | Monitoramento / Logs |
| `/jaco_execution/executar_ciclo` | `std_srvs/Trigger` | `grasp_executor_node.py` | Operador / Experimentos |
| `/jaco_execution/ir_para_home` | `std_srvs/Trigger` | `grasp_executor_node.py` | Operador / Experimentos |

**Nota sobre profundidade (`depth`):**
* `16UC1`: valores em milímetros -> converter com `depth_m = img.astype(np.float32) * 0.001`.
* `32FC1`: valores em metros -> usar diretamente, filtrando `NaN` e `Inf`.
* Na RealSense física, configure `align_depth:=true` e altere `topico_depth` em `perception.yaml` para `/camera/aligned_depth_to_color/image_raw`.

---

## 4. Mensagens Customizadas

### 4.1 `jaco_perception/msg/ObjetoDetectado.msg`
```text
std_msgs/Header header
string classe
string id_objeto
float32 confianca
geometry_msgs/Pose pose_base
geometry_msgs/Vector3 dimensoes_m
uint32 num_pontos
```

### 4.2 `jaco_grasp/msg/GraspCandidato.msg`
```text
std_msgs/Header header
string objeto_id
string classe
string tipo_abordagem
geometry_msgs/PoseStamped pre_grasp_pose
geometry_msgs/PoseStamped grasp_pose
geometry_msgs/PoseStamped retreat_pose
float32 abertura_garra
float32 score
```

### 4.3 `jaco_active_viewpoint/msg/ViewpointCandidato.msg`
```text
std_msgs/Header header
string objeto_id
geometry_msgs/PoseStamped camera_pose
geometry_msgs/Point alvo
float32 azimute_rad
float32 elevacao_rad
float32 score
string motivo
```

---

## 5. Colunas do CSV de Experimento (`experiments/resultados_*.csv`)

`timestamp_iso,id_experimento,cenario_id,semente,metodo,sucesso_grasp,num_vistas,distancia_camera_m,tempo_ciclo_s,vistas_validas,vistas_tentadas,taxa_vistas_validas,motivo_falha`
