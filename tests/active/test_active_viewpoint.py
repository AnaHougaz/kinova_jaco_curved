"""Testes automatizados (pytest) para jaco_active_viewpoint sem depender de ROS."""

import math
import os
import sys

import numpy as np

RAIZ_REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, os.path.join(RAIZ_REPO, "jaco_active_viewpoint", "scripts"))

import active_viewpoint_node as av  # noqa: E402

CFG_AV = {
    "r_min": 0.25,
    "r_max": 0.80,
    "z_min": 0.22,
    "z_max": 0.85,
    "w_alcance": 0.35,
    "w_novidade": 0.35,
    "w_elev": 0.20,
    "w_prox": 0.10,
}


def test_look_at_aponta_eixo_z_para_alvo_e_y_para_baixo():
    cam = np.array([0.2, 0.0, 0.5], dtype=np.float64)
    alvo = np.array([0.5, 0.0, 0.05], dtype=np.float64)
    qx, qy, qz, qw = av.look_at_quaternion(cam, alvo)
    assert abs(math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw) - 1.0) < 1e-6

    z_col = np.array([2 * (qx * qz + qy * qw), 2 * (qy * qz - qx * qw), 1 - 2 * (qx * qx + qy * qy)])
    y_col = np.array([2 * (qx * qy - qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz + qx * qw)])
    esperado = (alvo - cam) / np.linalg.norm(alvo - cam)
    assert float(np.dot(z_col, esperado)) > 0.999
    assert y_col[2] < 0.0


def test_rejeita_viewpoint_ocluso_por_obstaculo():
    alvo = np.array([0.45, 0.0, 0.05], dtype=np.float64)
    dir_vec = np.array([0.0, 0.7071, 0.7071], dtype=np.float64)
    cam_pos = alvo + 0.38 * dir_vec

    meio = 0.5 * (cam_pos + alvo)
    obstaculos = [(meio - 0.05, meio + 0.05)]

    score_livre = av.avaliar_viewpoint_puro(cam_pos, dir_vec, math.radians(45), [], alvo, CFG_AV, [])
    score_ocluso = av.avaliar_viewpoint_puro(cam_pos, dir_vec, math.radians(45), [], alvo, CFG_AV, obstaculos)
    assert score_livre > 0.0
    assert score_ocluso == -1.0
