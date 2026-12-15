#!/usr/bin/env python3
"""Cena com varias caixas: micofenolato (alvo) com o rotulo PARCIALMENTE tapado + 2 caixas vizinhas.

Rode sempre DEPOIS do sync (ele apaga as caixas extras e recoloca o alvo):
  rosrun jaco_sim sync_gazebo_lab.py lado && rosrun jaco_sim planning_scene_lab.py lado
  python3 cena_multicaixas.py [deslocamento_x_m]   # padrao 0.065 = tapa ~metade; 0.10 = tapa menos
"""
import os
import shutil
import sys

import cv2
import numpy as np
import rospy
import tf2_ros
from gazebo_msgs.msg import ModelStates
from gazebo_msgs.srv import DeleteModel, SpawnModel
from geometry_msgs.msg import Pose

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from sync_gazebo_lab import mat_to_pose, pose_to_mat  # noqa: E402

MODELS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "models")


def criar_modelo(nome, dose, cor_bgr):
    """Copia o modelo do micofenolato trocando nome e rotulo."""
    mid = "caixa_" + nome.lower()
    src, dst = os.path.join(MODELS, "caixa_micofenolato"), os.path.join(MODELS, mid)
    if os.path.isdir(dst):
        shutil.rmtree(dst)
    os.makedirs(os.path.join(dst, "materials", "scripts"))
    os.makedirs(os.path.join(dst, "materials", "textures"))

    def troca(t):
        return (t.replace("caixa_micofenolato", mid).replace("CaixaMicofenolato", "Caixa" + nome.title())
                .replace("frente_micofenolato", "frente_" + nome.lower()))

    for a, b in (("model.sdf", "model.sdf"), ("model.config", "model.config"),
                 ("materials/scripts/caixa_micofenolato.material", f"materials/scripts/{mid}.material")):
        with open(os.path.join(src, a)) as f, open(os.path.join(dst, b), "w") as g:
            g.write(troca(f.read()))
    img = np.full((700, 1024, 3), 245, np.uint8)
    cv2.rectangle(img, (0, 0), (1024, 95), cor_bgr, -1)
    cv2.rectangle(img, (0, 605), (1024, 700), (35, 35, 190), -1)
    f = cv2.FONT_HERSHEY_SIMPLEX
    cv2.putText(img, "MEDICAMENTO GENERICO", (40, 62), f, 1.3, (255, 255, 255), 3, cv2.LINE_AA)
    cv2.putText(img, nome, (45, 280), f, 3.0, (20, 20, 20), 8, cv2.LINE_AA)
    cv2.putText(img, dose, (45, 420), f, 2.3, (40, 40, 40), 5, cv2.LINE_AA)
    cv2.imwrite(os.path.join(dst, "materials", "textures", f"frente_{nome.lower()}.png"), img)
    with open(os.path.join(dst, "model.sdf")) as g:
        return mid, g.read()


def main():
    rospy.init_node("cena_multicaixas", anonymous=True)
    args = rospy.myargv()[1:]
    dx = float(args[0]) if args else 0.065
    st = rospy.wait_for_message("/gazebo/model_states", ModelStates, timeout=10.0)
    robo = next(i for i, n in enumerate(st.name) if any(k in n.lower() for k in ("j2n6s300", "jaco", "robot")))
    buf = tf2_ros.Buffer()
    _listener = tf2_ros.TransformListener(buf)
    T_rb = None
    for pai in ("root", "world"):
        try:
            tr = buf.lookup_transform(pai, "j2n6s300_link_base", rospy.Time(0), rospy.Duration(3.0)).transform
            p = Pose()
            p.position.x, p.position.y, p.position.z = tr.translation.x, tr.translation.y, tr.translation.z
            p.orientation = tr.rotation
            T_rb = pose_to_mat(p)
            break
        except Exception:
            pass
    if T_rb is None:
        raise SystemExit("TF da base do robo indisponivel")
    T_wb = pose_to_mat(st.pose[robo]).dot(T_rb)
    spawn = rospy.ServiceProxy("/gazebo/spawn_sdf_model", SpawnModel)
    apagar = rospy.ServiceProxy("/gazebo/delete_model", DeleteModel)
    # alvo em (-0.385, -0.240), rotulo para +Y. O PARACETAMOL fica 5.5 cm a frente dele.
    caixas = [("PARACETAMOL", "750 mg", (60, 130, 30), -0.385 + dx, -0.125),
              ("LOSARTANA", "50 mg", (150, 60, 120), -0.150, -0.350)]
    for nome, dose, cor, x, y in caixas:
        mid, sdf = criar_modelo(nome, dose, cor)
        if mid in st.name:
            apagar(mid)
            rospy.sleep(0.5)
        T = np.eye(4)
        T[:3, :3] = [[0, -1, 0], [1, 0, 0], [0, 0, 1]]  # yaw 90: rotulo para +Y
        T[:3, 3] = [x, y, 0.045]
        r = spawn(mid, sdf, "", mat_to_pose(T_wb.dot(T)), "world")
        print(f"{mid}: {r.success} {r.status_message}")


if __name__ == "__main__":
    main()
