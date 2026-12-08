"""Testes automatizados (pytest) para gerar_cena.py — não requerem ROS rodando."""

import os
import sys
import xml.etree.ElementTree as ET

import pytest
import yaml

RAIZ_REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, os.path.join(RAIZ_REPO, "jaco_sim", "scripts"))

import gerar_cena  # noqa: E402


def test_geracao_consistente_world_e_planning_scene(tmp_path):
    """Garante que .world e planning_scene_lab.yaml refletem 1-para-1 o lab_layout.yaml."""
    layout_path = os.path.join(RAIZ_REPO, "lab_layout.yaml")
    world_out = str(tmp_path / "jaco_lab.world")
    scene_out = str(tmp_path / "planning_scene_lab.yaml")

    ret = gerar_cena.main(
        ["--layout", layout_path, "--world-out", world_out, "--scene-out", scene_out]
    )
    assert ret == 0
    assert os.path.isfile(world_out)
    assert os.path.isfile(scene_out)

    with open(layout_path, "r", encoding="utf-8") as f:
        layout = yaml.safe_load(f)
    with open(scene_out, "r", encoding="utf-8") as f:
        scene = yaml.safe_load(f)

    tree = ET.parse(world_out)
    root = tree.getroot()
    world_elem = root.find("world")
    assert world_elem is not None
    modelos_gazebo = {m.attrib["name"]: m for m in world_elem.findall("model")}
    assert "tabuleiro_calibracao" in modelos_gazebo

    objetos_scene = {o["nome"]: o for o in scene["objetos"]}
    for obs in layout["obstaculos"]:
        nome = obs["nome"]
        assert nome in modelos_gazebo, f"Obstáculo {nome} ausente no .world"
        if obs.get("colisao_moveit", True):
            assert nome in objetos_scene, f"Obstáculo {nome} ausente no planning_scene_lab.yaml"
            esperado_pos = list(obs["posicao"])
            esperado_pos[2] += float(obs.get("folga_moveit_z_m", 0.0))
            assert objetos_scene[nome]["posicao"] == pytest.approx(esperado_pos)
            assert objetos_scene[nome]["dimensoes"] == pytest.approx(obs["dimensoes"])
            assert len(objetos_scene[nome]["orientacao_xyzw"]) == 4


def test_nenhum_obstaculo_sobrepoe_tabuleiro_calibracao():
    """Garante que obstáculos acima da mesa não invadem a área do tabuleiro 9x6."""
    layout = gerar_cena.carregar_layout(os.path.join(RAIZ_REPO, "lab_layout.yaml"))
    alvo = layout["alvo_calibracao"]
    cols, linhas = alvo["cantos_internos"]
    sq = float(alvo["tamanho_quadrado_m"])
    larg_x = (cols + 2) * sq
    larg_y = (linhas + 2) * sq
    cx, cy, _ = alvo["posicao_centro"]
    tab_x = (cx - larg_x / 2.0, cx + larg_x / 2.0)
    tab_y = (cy - larg_y / 2.0, cy + larg_y / 2.0)

    for obs in layout["obstaculos"]:
        if obs["nome"] == "mesa_robo":
            continue
        if obs["tipo"] != "box":
            continue
        ox, oy, oz = obs["posicao"]
        dx, dy, dz = obs["dimensoes"]
        if oz - dz / 2.0 > 0.05:
            continue
        sobrepoe_x = (ox - dx / 2.0) < tab_x[1] and (ox + dx / 2.0) > tab_x[0]
        sobrepoe_y = (oy - dy / 2.0) < tab_y[1] and (oy + dy / 2.0) > tab_y[0]
        assert not (sobrepoe_x and sobrepoe_y), (
            f"Obstáculo '{obs['nome']}' sobrepõe o tabuleiro de calibração!"
        )


def test_layout_invalido_dispara_erro(tmp_path):
    """Garante falha explícita se houver obstáculo duplicado."""
    layout_ruim = tmp_path / "ruim.yaml"
    layout_ruim.write_text(
        yaml.safe_dump(
            {
                "frame_referencia": "world",
                "alvo_calibracao": {"cantos_internos": [9, 6], "tamanho_quadrado_m": 0.03, "posicao_centro": [0, 0, 0]},
                "obstaculos": [
                    {"nome": "dup", "tipo": "box", "dimensoes": [1, 1, 1], "posicao": [0, 0, 0], "orientacao_rpy": [0, 0, 0]},
                    {"nome": "dup", "tipo": "box", "dimensoes": [1, 1, 1], "posicao": [0, 0, 0], "orientacao_rpy": [0, 0, 0]},
                ],
            }
        ),
        encoding="utf-8",
    )
    with pytest.raises(ValueError, match="duplicado"):
        gerar_cena.carregar_layout(str(layout_ruim))
