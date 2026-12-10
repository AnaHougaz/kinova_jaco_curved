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
    subgraph Host["Host Ubuntu"]
        T1["Terminal 1: Simulação"]
        T2["Terminal 2: RViz"]
        T3["Terminal 3: Scripts"]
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
    S1 -- "Juntas (PyKDL)" --> MI
    MI -- "Motores" --> GZ
    S1 -- "10 pares" --> F1
    F1 --> S2
    S2 -- "ANDREFF" --> F2
    F2 -- "TF camera_calibrada" --> RV
```

---

## Etapas do Pipeline

1. **[[Coleta_Poses|1. Coleta de Poses]]** — Coleta automatizada de 10 pares `(T_base_ee, T_cam_alvo)` com paralaxe.
2. **[[Calibracao|2. Calibração Hand-Eye]]** — Cálculo extrínseco $AX=XB$ (solver ANDREFF) e validação visual.
3. **[[Artefatos|3. Artefatos e Configs]]** — Estrutura de `jaco_lab.world`, `amostras_handeye.json` e `handeye.yaml`.
