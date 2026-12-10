# Mapa da Arquitetura: Host, Docker e ROS

Este mapa conecta os comandos executados no terminal do **Host Ubuntu** com os processos que rodam dentro do container **`kinova_hardware`** (ROS Noetic), seus efeitos no **Gazebo / MoveIt / RViz** e os arquivos gerados no repositório.

> **Notas relacionadas:** [[ESTADO]] | [[contratos]] | [[comandos]] | [[fase_2]]

---

## Fluxo Geral do Sistema

```mermaid
flowchart LR
    subgraph Host["Host Ubuntu (asusbook)"]
        T1["Terminal 1: Simulação Base"]
        T2["Terminal 2: RViz / Inspeção"]
        T3["Terminal 3: Scripts de Calibração"]
    end

    subgraph Docker["Container: kinova_hardware (ROS Noetic)"]
        GZ["Gazebo (jaco_lab.world)"]
        MI["MoveIt (group: arm)"]
        RV["RViz (Visualização 3D)"]
        S1["coleta_poses_calibracao.py"]
        S2["calibrar_handeye.py"]
        F1[("amostras_handeye.json")]
        F2[("handeye.yaml")]
    end

    T1 --> GZ & MI
    T2 --> RV
    T3 --> S1 & S2
    GZ -- "/camera/color/image_raw\n/j2n6s300/joint_states" --> S1
    S1 -- "Trajetórias juntas (PyKDL)" --> MI
    MI -- "Comandos motores" --> GZ
    S1 -- "Grava 10 pares" --> F1
    F1 --> S2
    S2 -- "Solver ANDREFF" --> F2
    F2 -- "TF camera_calibrada_optical" --> RV
```

---

## Índice do Pipeline

1. **[[01_CMD_Coleta_Poses]]** — Como o manipulador coleta 10 pares `(T_base_ee, T_cam_alvo)` com paralaxe sem colidir com a bancada.
2. **[[02_CMD_Calibracao_HandEye]]** — Cálculo extrínseco $AX=XB$ (solver ANDREFF), justificativa experimental e validação visual.
3. **[[03_Artefatos_Simulacao]]** — Estrutura e função de `jaco_lab.world`, `amostras_handeye.json` e `handeye.yaml`.
