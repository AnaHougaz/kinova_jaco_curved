"""Testes automatizados (pytest) para jaco_execution sem depender de ROS."""

import os
import sys

import numpy as np

RAIZ_REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, os.path.join(RAIZ_REPO, "jaco_execution", "scripts"))

import grasp_executor_node as ex  # noqa: E402


def test_conversao_camera_pose_para_ee_pose_reversivel():
    cam_pos = (0.40, 0.10, 0.45)
    cam_quat = (0.0, 0.70710678, 0.0, 0.70710678)
    ee_pos, ee_quat = ex.camera_pose_para_ee_pose(cam_pos, cam_quat, ex.T_EC_FALLBACK)

    T_be = np.eye(4)
    T_be[:3, :3] = ex.quat_para_matriz(ee_quat)
    T_be[:3, 3] = np.array(ee_pos)

    T_bc_rec = T_be @ ex.T_EC_FALLBACK
    assert np.allclose(T_bc_rec[:3, 3], np.array(cam_pos), atol=1e-6)
    assert np.allclose(T_bc_rec[:3, :3], ex.quat_para_matriz(cam_quat), atol=1e-6)


def test_mapeamento_largura_garra():
    assert abs(ex.largura_para_junta_garra(0.0, 0.085, 0.10, 1.15) - 1.15) < 1e-6
    assert abs(ex.largura_para_junta_garra(0.085, 0.085, 0.10, 1.15) - 0.10) < 1e-6
    meio = ex.largura_para_junta_garra(0.0425, 0.085, 0.10, 1.15)
    assert abs(meio - 0.625) < 1e-6
