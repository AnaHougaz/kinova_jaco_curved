#!/usr/bin/env python3
import os
import sys
import yaml

WORLD = """<?xml version="1.0"?>
<!-- jaco_lab.world - GERADO por gerar_cena.py a partir de lab_layout.yaml.
     Nao edite numeros aqui: troque as medidas no YAML e rode o gerador. -->
<sdf version="1.6">
  <world name="jaco_lab">
    <include><uri>model://ground_plane</uri></include>
    <include><uri>model://sun</uri></include>
    <physics type="ode"><max_step_size>0.001</max_step_size><real_time_factor>1.0</real_time_factor></physics>
{modelos}
  </world>
</sdf>
"""

MODELO = """    <model name="{nome}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} {z:.3f} 0 0 0</pose>
      <link name="link">
        <collision name="c"><geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry></collision>
        <visual name="v"><geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>
          <material><ambient>{cor} 1</ambient></material></visual>
      </link>
    </model>"""

def caixas(L):
    m, a, mesas, imp = L["medidas"], L["alturas"], L["mesas"], L["impressora"]
    A = m["A_base_ate_parede"]; B = m["B_base_ate_borda_esquerda"]; C = m["C_base_ate_impressora"]
    D = m["D_base_ate_borda_frente"]; E = m["E_vao_entre_mesas"]; F = m["F_borda_ate_computador"]
    P1 = m["P1_impressora_largura_y"]; P2 = m["P2_impressora_profundidade_x"]
    faltando = [k for k, v in list(m.items()) + list(a.items()) + list(mesas.items()) if v is None]
    if faltando:
        raise SystemExit("Preencha no YAML: " + ", ".join(faltando))
    d_par = imp["distancia_ate_parede"] or 0.0
    dz = a["mesa_pc_diferenca_z"] or 0.0
    return [
        ("parede", (-(A + 0.05), 0.0, a["parede_altura_modelo"] / 2), (0.10, 3.00, a["parede_altura_modelo"]), "0.8 0.8 0.8"),
        ("impressora_3d", (-(A - d_par - P2 / 2), (C + P1 / 2), a["impressora_altura"] / 2), (P2, P1, a["impressora_altura"]), "0.85 0.4 0.35"),
        ("mesa_robo", ((D - A) / 2, -(B - mesas["mesa_robo_largura_y"] / 2), -0.40), (A + D, mesas["mesa_robo_largura_y"], 0.80), "0.6 0.55 0.5"),
        ("mesa_pc", (D + E + mesas["mesa_pc_profundidade_x"] / 2, 0.0, dz - 0.40), (mesas["mesa_pc_profundidade_x"], mesas["mesa_pc_largura_y"], 0.80), "0.6 0.55 0.5"),
        ("computador", (D + E + F + 0.15, 0.0, dz + a["computador_altura"] / 2), (0.30, 0.55, a["computador_altura"]), "0.25 0.25 0.3"),
    ]

def main():
    entrada = sys.argv[1] if len(sys.argv) > 1 else "lab_layout.yaml"
    saida = sys.argv[2] if len(sys.argv) > 2 else "jaco_sim/worlds/jaco_lab.world"
    with open(entrada) as f:
        L = yaml.safe_load(f)
    cs = caixas(L)
    modelos = "\n".join(MODELO.format(nome=n, x=p[0], y=p[1], z=p[2], sx=s[0], sy=s[1], sz=s[2], cor=c) for n, p, s, c in cs)
    snip = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "models_tabuleiro.snip")
    if os.path.exists(snip):
        with open(snip) as fs:
            modelos += "\n" + fs.read().rstrip()
    with open(saida, "w") as f:
        f.write(WORLD.format(modelos=modelos))
    for n, p, s, _ in cs:
        print(f"{n:<16} centro=({p[0]:+.2f}, {p[1]:+.2f}, {p[2]:+.2f})  tamanho=({s[0]:.2f}, {s[1]:.2f}, {s[2]:.2f})")
    print("Escrito:", saida)

if __name__ == "__main__":
    main()
