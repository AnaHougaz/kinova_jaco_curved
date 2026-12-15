"""Experimento: a leitura do rotulo melhora com o NBV? Nao pega a caixa, so le.

Uso (com a cena ja montada, 1 caixa ou varias):
  python3 core/comparar_nbv.py joint_states:=/j2n6s300/joint_states --repeticoes 10 --nome multi

Em cada repeticao as caixas sao sorteadas numa pose nova e TODOS os modos partem dessa mesma pose:
  sem_nbv            so a vista de aproximacao
  vista_aleatoria    mesmas vistas alcancaveis, mas escolhidas ao acaso
  nbv_sem_oclusao    NBV sem o termo de visibilidade
  nbv_completo       NBV com o termo de visibilidade
A pose real do Gazebo so e usada para saber qual caixa do mapa e o alvo (isola a etapa de leitura).
"""
import _path  # noqa: F401
import argparse
import copy
import csv
import sys

import numpy as np
import rospy
from scipy.spatial.transform import Rotation as Rot

import config as cfg
import core.gazebo_nbv_node as g
from core.multi_caixas import ALVO, MultiBoxRunner

MODOS = ("sem_nbv", "vista_aleatoria", "nbv_sem_oclusao", "nbv_completo")
OPC = argparse.Namespace(repeticoes=10, nome="teste", vistas=3, modos=list(MODOS), semente=0)


class Comparador(MultiBoxRunner):
    modo = "nbv_completo"

    def score_candidate(self, *a, **k):
        if self.modo == "vista_aleatoria":
            return float(self.sorteio.random())
        return super().score_candidate(*a, **k)

    def should_switch_view(self, nova, atual):
        return True if self.modo == "vista_aleatoria" else super().should_switch_view(nova, atual)

    def _poses_caixas(self):
        from gazebo_msgs.msg import ModelStates
        st = rospy.wait_for_message("/gazebo/model_states", ModelStates, timeout=5.0)
        return {n: copy.deepcopy(p) for n, p in zip(st.name, st.pose) if n.startswith("caixa_")}

    def _por_caixas(self, poses, rng=None):
        """Recoloca as caixas; com rng, desloca cada uma +/-1.5 cm e gira +/-10 graus."""
        from gazebo_msgs.msg import ModelState
        from gazebo_msgs.srv import SetModelState
        srv = rospy.ServiceProxy("/gazebo/set_model_state", SetModelState)
        for nome, pose in poses.items():
            m = ModelState()
            m.model_name, m.reference_frame, m.pose = nome, "world", copy.deepcopy(pose)
            if rng is not None:
                dx, dy = rng.uniform(-0.015, 0.015, 2)
                m.pose.position.x += dx
                m.pose.position.y += dy
                q = pose.orientation
                r = Rot.from_euler("z", rng.uniform(-10, 10), degrees=True) * Rot.from_quat([q.x, q.y, q.z, q.w])
                q = m.pose.orientation
                q.x, q.y, q.z, q.w = [float(v) for v in r.as_quat()]
            srv(m)
        rospy.sleep(1.0)

    def _um_modo(self, modo, alvo_idx, rep):
        self.modo = modo
        self.usar_visibilidade = modo == "nbv_completo"
        self.max_nbv_views = 0 if modo == "sem_nbv" else OPC.vistas
        self.sorteio = np.random.default_rng(1000 * OPC.semente + rep)
        self.go_to_home_ready_pose()
        log, t0 = [], rospy.get_time()
        ok = self.inspecionar(alvo_idx, log) is not None
        c = self.caixas[alvo_idx]
        T, _ = self.lookup_transforms()
        return dict(repeticao=rep, modo=modo, aproximou=ok, vistas=len(log),
                    leitura=self.best_episode_drug or "", conf=round(float(self.best_episode_ocr_conf), 2),
                    acertou=bool(ok and c["remedio"] == self.alvo),
                    remedio_errado=bool(ok and c["remedio"] not in (None, self.alvo)),
                    visibilidade_final=round(self.visibilidade_real(T[:3, 3], c["centro"]), 2),
                    tempo_s=round(rospy.get_time() - t0, 1))

    def run_episode(self):
        self._ep = {}
        poses, linhas, sem_mapa = self._poses_caixas(), [], 0
        if self.moveit_box_id not in poses:
            raise SystemExit(f"{self.moveit_box_id} nao esta na cena; rode o sync antes")
        saida = cfg.NBV_OUTPUT_DIR / f"comparacao_{OPC.nome}.csv"
        rng = np.random.default_rng(OPC.semente)
        try:
            for rep in range(OPC.repeticoes):
                if rospy.is_shutdown():
                    break
                self._por_caixas(poses, None if rep == 0 else rng)
                self.atual = None
                self._cena_vizinhas(None)
                self.go_to_home_ready_pose()
                self.mapear()
                real = self._gazebo_box_truth_base()
                d = [np.hypot(*(c["centro"][:2] - real[0][:2])) for c in self.caixas] if real is not None else []
                if not len(d) or min(d) > 0.07:
                    sem_mapa += 1
                    rospy.logwarn(f"[Comparacao] repeticao {rep}: alvo nao apareceu no mapa, descartada em todos os modos")
                    continue
                # a ordem dos modos gira para nenhum ser sempre o primeiro
                k = rep % len(OPC.modos)
                for modo in OPC.modos[k:] + OPC.modos[:k]:
                    rospy.loginfo(f"\n########## repeticao {rep + 1}/{OPC.repeticoes} | {modo} ##########")
                    linhas.append(self._um_modo(modo, int(np.argmin(d)), rep))
                    rospy.loginfo(f"[Comparacao] {linhas[-1]}")
                    with open(saida, "w", newline="", encoding="utf-8") as f:  # salva a cada teste
                        w = csv.DictWriter(f, fieldnames=list(linhas[0]))
                        w.writeheader()
                        w.writerows(linhas)
        finally:
            self._por_caixas(poses)
        self.atual = None
        self.go_to_home_ready_pose()
        print(resumo(linhas, OPC.modos))
        print(f"\nRepeticoes sem o alvo no mapa: {sem_mapa}/{OPC.repeticoes}\nDados: {saida}")
        return self._ep


def resumo(linhas, modos):
    out = ["", "| Modo | Leu o remedio certo | Confirmou remedio errado | Confianca media | Visibilidade final | Vistas | Tempo (s) |",
           "|---|---|---|---|---|---|---|"]
    for m in modos:
        q = [x for x in linhas if x["modo"] == m]
        if q:
            n, med = len(q), lambda k: np.mean([x[k] for x in q])
            ac, er = sum(x["acertou"] for x in q), sum(x["remedio_errado"] for x in q)
            out.append(f"| {m} | {ac}/{n} ({100 * ac / n:.0f}%) | {er}/{n} | {med('conf'):.2f} | "
                       f"{100 * med('visibilidade_final'):.0f}% | {med('vistas'):.1f} | {med('tempo_s'):.0f} |")
    return "\n".join(out)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(add_help=False)
    ap.add_argument("--repeticoes", type=int, default=10)
    ap.add_argument("--nome", default="teste", help="sufixo do CSV (ex.: uma_caixa, multi)")
    ap.add_argument("--vistas", type=int, default=3, help="maximo de vistas extras")
    ap.add_argument("--modos", nargs="+", choices=MODOS, default=list(MODOS))
    ap.add_argument("--semente", type=int, default=0)
    OPC, resto = ap.parse_known_args()
    sys.argv = [sys.argv[0]] + resto
    g.GazeboNBVRunner = Comparador
    g.main()
