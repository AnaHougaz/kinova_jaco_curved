"""Testes automatizados (pytest) do pipeline de percepção RGB-D sem depender de ROS."""

import os
import sys

import numpy as np

RAIZ_REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, os.path.join(RAIZ_REPO, "jaco_perception", "scripts"))

import detector_objetos_rgbd as det  # noqa: E402


def test_ransac_remove_plano_da_mesa():
    rng = np.random.default_rng(7)
    mesa = np.column_stack([rng.uniform(-0.3, 0.3, 300), rng.uniform(-0.3, 0.3, 300), np.full(300, 0.80)])
    objeto = np.column_stack([rng.uniform(-0.03, 0.03, 60), rng.uniform(-0.03, 0.03, 60), np.full(60, 0.75)])
    nuvem = np.vstack([mesa, objeto])

    plano, inliers = det.segmentar_plano_mesa_ransac(nuvem, iteracoes=60, limiar_m=0.01, semente=7)
    assert plano is not None
    assert int(np.count_nonzero(inliers)) >= 290

    restante = det.remover_plano_e_outliers(nuvem, plano, limiar_m=0.015)
    assert len(restante) >= 50
    assert abs(float(np.mean(restante[:, 2])) - 0.75) < 0.01


def test_deteccao_completa_objeto_sintetico():
    h, w = 240, 320
    K = np.array([[300.0, 0.0, 160.0], [0.0, 300.0, 120.0], [0.0, 0.0, 1.0]], dtype=np.float64)

    bgr = np.full((h, w, 3), 120, dtype=np.uint8)
    depth = np.full((h, w), 0.80, dtype=np.float32)
    bgr[90:150, 130:190] = (10, 10, 230)
    depth[90:150, 130:190] = 0.72

    T_bc = np.eye(4, dtype=np.float64)
    classes = {
        "cubo_vermelho": {"h_min": 0, "h_max": 12, "s_min": 100, "s_max": 255, "v_min": 60, "v_max": 255}
    }
    params = {
        "passo_pixel": 2,
        "depth_min_m": 0.15,
        "depth_max_m": 1.50,
        "ransac_iteracoes": 60,
        "ransac_limiar_plano_m": 0.015,
        "min_pontos_objeto": 30,
        "dimensao_min_m": 0.02,
        "dimensao_max_m": 0.30,
    }

    objetos = det.detectar_objetos_em_frame(bgr, depth, K, T_bc, classes, params)
    assert len(objetos) == 1
    obj = objetos[0]
    assert obj["classe"] == "cubo_vermelho"
    assert abs(obj["posicao"][2] - 0.72) < 0.015
    assert obj["dimensoes_m"][0] > 0.05
