"""Testes automatizados (pytest) para jaco_grasp sem depender de ROS."""

import os
import sys

RAIZ_REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, os.path.join(RAIZ_REPO, "jaco_grasp", "scripts"))

import grasp_estimator_node as ge  # noqa: E402

CFG_PADRAO = {
    "r_min": 0.22,
    "r_max": 0.85,
    "z_mesa": 0.00,
    "margem_mesa": 0.025,
    "abertura_max": 0.085,
    "margem_abertura": 0.015,
    "offset_palma": 0.04,
    "pre_dist": 0.12,
    "retreat_dist": 0.15,
    "w_alcance": 0.35,
    "w_folga": 0.30,
    "w_largura": 0.25,
    "w_top": 0.10,
}


def test_gera_top_down_e_side_grasp_para_objeto_valido():
    candidatos = ge.gerar_candidatos_puros((0.45, 0.05, 0.06), (0.05, 0.05, 0.08), CFG_PADRAO)
    tipos = {c["tipo_abordagem"] for c in candidatos}
    assert "top_down" in tipos
    assert "side_grasp" in tipos
    melhor = max(candidatos, key=lambda c: c["score"])
    assert 0.0 < melhor["score"] <= 1.0


def test_rejeita_objeto_fora_do_alcance_ou_largo_demais():
    fora = ge.gerar_candidatos_puros((1.50, 0.0, 0.05), (0.04, 0.04, 0.06), CFG_PADRAO)
    assert len(fora) == 0

    largo = ge.gerar_candidatos_puros((0.45, 0.0, 0.05), (0.15, 0.15, 0.06), CFG_PADRAO)
    assert len(largo) == 0
