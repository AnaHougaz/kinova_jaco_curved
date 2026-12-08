#!/usr/bin/env python3
import json
import math
import yaml
import numpy as np
import cv2

IN_PATH = "/root/catkin_ws/src/my_workspace/jaco_perception/config/amostras_handeye.json"
OUT_PATH = "/root/catkin_ws/src/my_workspace/jaco_perception/config/handeye.yaml"

T_REF = np.array([0.0706, 0.0175, -0.0675])
RPY_REF = [0.0, 0.0, 0.0]
ALVO_REF = np.array([0.25, -0.15, 0.0025])


def rot_to_rpy_deg(R):
    sy = math.sqrt(R[0, 0] ** 2 + R[1, 0] ** 2)
    if sy > 1e-6:
        roll = math.atan2(R[2, 1], R[2, 2])
        pitch = math.atan2(-R[2, 0], sy)
        yaw = math.atan2(R[1, 0], R[0, 0])
    else:
        roll = math.atan2(-R[1, 2], R[1, 1])
        pitch = math.atan2(-R[2, 0], sy)
        yaw = 0.0
    return [math.degrees(roll), math.degrees(pitch), math.degrees(yaw)]


def main():
    with open(IN_PATH, "r") as f:
        amostras = json.load(f)

    print(f"Total de amostras carregadas: {len(amostras)}")

    R_g2b, t_g2b, R_t2c, t_t2c = [], [], [], []
    cam_translations = []

    for a in amostras:
        T_be = np.array(a["T_base_ee"], dtype=np.float64)
        T_ct = np.array(a["T_cam_alvo"], dtype=np.float64)
        R_g2b.append(T_be[:3, :3])
        t_g2b.append(T_be[:3, 3].reshape(3, 1))
        R_t2c.append(T_ct[:3, :3])
        t_t2c.append(T_ct[:3, 3].reshape(3, 1))
        cam_translations.append(T_ct[:3, 3])

    std_cam = np.std(cam_translations, axis=0)
    if np.linalg.norm(std_cam) < 1e-4:
        print("AVISO: T_cam_alvo quase nao varia entre amostras (camera_falsa.py rodando?)")

    R_c2g, t_c2g = cv2.calibrateHandEye(
        R_g2b, t_g2b, R_t2c, t_t2c, method=cv2.CALIB_HAND_EYE_ANDREFF
    )

    T_ec = np.eye(4)
    T_ec[:3, :3] = R_c2g
    T_ec[:3, 3] = t_c2g.flatten()

    t_est = T_ec[:3, 3]
    rpy_est = rot_to_rpy_deg(R_c2g)
    erro_t_mm = np.linalg.norm(t_est - T_REF) * 1000.0

    alvos_base = np.array([
        (np.array(a["T_base_ee"]) @ T_ec @ np.array(a["T_cam_alvo"]))[:3, 3]
        for a in amostras
    ])
    alvo_media = np.mean(alvos_base, axis=0)
    alvo_std = np.std(alvos_base, axis=0)

    print("\n=== T_ee_cam (T_EC) estimado ===")
    print("Translacao [x, y, z] (m):", np.round(t_est, 4).tolist())
    print("Gabarito   [x, y, z] (m):", T_REF.tolist())
    print(f"Erro de translacao: {erro_t_mm:.2f} mm")
    print("RPY estimado (graus):", [round(x, 2) for x in rpy_est])
    print("RPY gabarito (graus):", RPY_REF)

    print("\n=== Consistencia do alvo na base ===")
    print("Media  [x, y, z] (m):", np.round(alvo_media, 4).tolist())
    print("Desvio [x, y, z] (m):", np.round(alvo_std, 4).tolist())
    print("Spawn esperado   (m):", ALVO_REF.tolist())

    dados_yaml = {
        "parent_frame": "j2n6s300_link_6",
        "child_frame": "camera_link",
        "num_amostras": len(amostras),
        "translation": [float(x) for x in t_est],
        "rpy_deg": [float(x) for x in rpy_est],
        "T_ee_cam": T_ec.tolist(),
        "alvo_base_media": [float(x) for x in alvo_media],
        "alvo_base_std": [float(x) for x in alvo_std],
    }

    with open(OUT_PATH, "w") as f:
        yaml.safe_dump(dados_yaml, f, sort_keys=False)

    print(f"\nSalvo em: {OUT_PATH}")


if __name__ == "__main__":
    main()
