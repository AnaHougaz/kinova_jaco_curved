---
title: "Mapa Geral"
---

# Mapa da Arquitetura: Host, Docker e ROS

Conecta os comandos do **Host Ubuntu** com os nós dentro do container **`kinova_hardware`** (ROS Noetic), seus efeitos no **Gazebo / MoveIt / RViz** e os artefatos gerados.

> **Notas:** [[ESTADO|Estado]] | [[contratos|Contratos]] | [[open|Comandos]]

---

## Fluxo Geral do Sistema

```mermaid
flowchart LR
    %% --- ARQUIVOS E PARÂMETROS ---
    subgraph CFG["Arquivos & Parâmetros (.xacro / .urdf / .srdf / .yaml)"]
        URDF["URDF file / .xacro\n(cinemática, links, juntas, malhas)"]
        SRDF["SRDF + YAML\n(MoveIt: grupos, colisões, controladores)"]
    end

    %% --- TERMINAL 1: GAZEBO & SIMULAÇÃO ---
    subgraph T1["Terminal 1 — Simulação (Gazebo / ROS Noetic)"]
        DESC[/"/robot_description\n(Parâmetro ROS com XML do URDF)"/]
        SPAWN["Spawn script\n(gazebo_ros spawn_model)"]
        GZ["Gazebo (gzserver / gzclient)\n+ mundo (.world)"]
        JSP_P["Joint state publisher plugin\n(Gazebo -> /joint_states)"]
        SENS_P["Sensor plugins\n(IMU / Câmara RGB-D)"]
        CTRL_P["Joint controller plugin\n(gazebo_ros_control)"]
    end

    %% --- TÓPICOS E TF ---
    subgraph BUS["Tópicos, Mensagens & TF"]
        GUI["joint_state_publisher_gui\n(Sliders - apenas testes sem controlador)"]
        JS[/"/joint_states\n(sensor_msgs/JointState)"/]
        RSP["robot_state_publisher\n(Nó ROS)"]
        TF[/"TF system (tf2)\n(/tf e /tf_static)"/]
        T_IMU[/"Tópicos de Sensores\n(/imu/data, /camera/...)"/]
        CMD[/"control input\n(Comandos / Trajetórias)"/]
    end

    %% --- TERMINAL 2: MOVEIT & RVIZ ---
    subgraph T2["Terminal 2 — Planejamento & Visualização"]
        MG["MoveIt (move_group)\n(IK, colisão, trajetória)"]
        RVIZ["RViz\n(Visualização 3D & diagnóstico)"]
    end

    %% --- TERMINAL 3: APLICAÇÃO / NBV / OCR ---
    subgraph T3["Terminal 3 — Aplicação / Percepção"]
        APP["Nós de Aplicação\n(NBV, Detector, OCR, Scripts)"]
    end

    %% Ligações principais do caderno
    URDF -->|"carrega em"| DESC
    DESC -->|"cópia do URDF"| RSP
    DESC -->|"lido pelo spawn"| SPAWN
    SPAWN -->|"insere modelo"| GZ

    GUI -.->|"opcional / testes"| JS
    GZ --- JSP_P
    JSP_P -->|"publica estados"| JS
    JS -->|"JointState message"| RSP
    RSP -->|"TF transformations"| TF

    GZ --- SENS_P
    SENS_P -->|"publica leituras"| T_IMU

    GZ --- CTRL_P
    CMD -->|"comando de junta/trajetória"| CTRL_P

    %% Integração com MoveIt, RViz e Aplicação
    SRDF --> MG
    DESC --> MG
    DESC --> RVIZ
    JS --> MG
    JS --> RVIZ
    TF --> MG
    TF --> RVIZ
    T_IMU --> RVIZ
    T_IMU --> APP
    TF --> APP
    APP -->|"objetivo / trajetória"| MG
    MG -->|"FollowJointTrajectory"| CMD
```
---

## Etapas do Pipeline

1. **[[Coleta_Poses|1. Coleta de Poses]]** — Coleta automatizada de 10 pares `(T_base_ee, T_cam_alvo)` com paralaxe.
2. **[[Calibracao|2. Calibração Hand-Eye]]** — Cálculo extrínseco $AX=XB$ (solver ANDREFF) e validação visual.
3. **[[Artefatos|3. Artefatos e Configs]]** — Estrutura de `jaco_lab.world`, `amostras_handeye.json` e `handeye.yaml`.
