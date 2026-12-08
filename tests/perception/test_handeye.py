"""Testes automatizados (pytest) da calibração Hand-Eye com T_EC sintética conhecida."""

import os
import sys

import numpy as np
import yaml

RAIZ_REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, os.path.join(RAIZ_REPO, "jaco_perception", "scripts"))

import coleta_poses_calibracao as he  # noqa: E402


def test_recuperacao_T_EC_sintetica_sem_ruido():
    R_g2b, t_g2b, R_t2c, t_t2c, T_ec_true = he.gerar_amostras_fake(num_poses=18, semente=123)
    solucao = he.resolver_handeye_multiplos_metodos(R_g2b, t_g2b, R_t2c, t_t2c)

    for nome in ["TSAI", "PARK", "DANIILIDIS"]:
        est = solucao["metodos"][nome]
        erro_t = float(np.linalg.norm(est["t"] - T_ec_true[:3, 3]))
        erro_r = he.erro_angular_deg(est["R"], T_ec_true[:3, :3])
        assert erro_t < 1e-4, f"Método {nome} excedeu tolerância de translação: {erro_t} m"
        assert erro_r < 0.05, f"Método {nome} excedeu tolerância de rotação: {erro_r} deg"

    assert solucao["erro_translacao_max_m"] < 1e-4
    assert solucao["erro_rotacao_max_deg"] < 0.05


def test_poses_hemisferio_apontam_camera_para_alvo():
    alvo = np.array([0.35, -0.15, 0.0], dtype=np.float64)
    poses_ee = he.gerar_poses_calibracao_hemisferio(tuple(alvo), num_poses=9)
    assert len(poses_ee) == 9

    for p in poses_ee:
        T_be = he.montar_T(he.quaternion_para_matriz(list(p[3:7])), np.array(p[0:3]))
        T_bc = T_be @ he.T_EC_NOMINAL
        pos_cam = T_bc[:3, 3]
        z_cam = T_bc[:3, 2]
        direcao_real = alvo - pos_cam
        direcao_real /= np.linalg.norm(direcao_real)
        assert float(np.dot(z_cam, direcao_real)) > 0.999


def test_pipeline_fake_salva_yaml_e_json(tmp_path):
    yaml_out = str(tmp_path / "handeye.yaml")
    json_out = str(tmp_path / "amostras.json")
    ret = he.main(["--fake", "--num-poses", "12", "--saida-yaml", yaml_out, "--saida-json", json_out])
    assert ret == 0
    assert os.path.isfile(yaml_out)
    assert os.path.isfile(json_out)

    with open(yaml_out, "r", encoding="utf-8") as f:
        dados = yaml.safe_load(f)
    assert dados["modo_coleta"] == "fake"
    assert dados["num_amostras"] == 12
    assert len(dados["transformacao_T_EC"]["translacao_m"]) == 3
    assert len(dados["transformacao_T_EC"]["rotacao_xyzw"]) == 4
    assert len(dados["transformacao_T_EC"]["matriz_4x4"]) == 4
