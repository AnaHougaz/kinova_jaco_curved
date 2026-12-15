"""Busca de um medicamento entre VARIAS caixas, com NBV ciente de oclusao.

Uso: python3 core/multi_caixas.py joint_states:=/j2n6s300/joint_states --alvo MICOFENOLATO
Etapas: mapeia todas as caixas -> inspeciona uma a uma (OCR + NBV) -> pega so a que confirmou o alvo.
"""
import _path  # noqa: F401
import argparse
import json
import sys
from dataclasses import asdict

import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped

import config as cfg
import core.gazebo_nbv_node as g

MAP_MIN_SCORE = 0.70   # confianca minima para entrar no mapa
MAP_MERGE_DIST = 0.07  # deteccoes mais proximas que isso sao a mesma caixa
MIN_TOP_Z = 0.025      # tampa mais baixa que isso e mesa, nao caixa
TABLE_Z = -0.010
ALVO = "MICOFENOLATO"


class MultiBoxRunner(g.GazeboNBVRunner):
    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.alvo = ALVO
        self.moveit_box_id = "caixa_" + self.alvo.lower()
        self.caixas = []
        self.atual = None  # indice da caixa em inspecao
        self.usar_visibilidade = True  # False = NBV sem o termo de oclusao (ablacao)

    # ---------- mascara: so a caixa em inspecao aparece para o detector e o OCR ----------
    def wait_for_frames(self, *a, **k):
        rgb, depth = super().wait_for_frames(*a, **k)
        if self.atual is None or len(self.caixas) < 2:
            return rgb, depth
        T, _ = self.lookup_transforms()
        d = np.nan_to_num(depth.astype(np.float32))
        if np.any(d > 0) and np.median(d[d > 0]) > 10.0:
            d = d / 1000.0
        i = cfg.CAMERA_INTRINSICS
        v, u = np.indices(d.shape)
        P = np.stack([(u - i["cx"]) * d / i["fx"], (v - i["cy"]) * d / i["fy"], d], -1) @ T[:3, :3].T + T[:3, 3]
        centros = np.array([c["centro"][:2] for c in self.caixas])
        dist = np.linalg.norm(P[..., None, :2] - centros, axis=-1)
        perto = np.argmin(dist, axis=-1)
        outra = (d > 0) & (P[..., 2] > TABLE_Z + 0.012) & (perto != self.atual) & (dist.min(-1) < 0.11)
        rgb, depth = rgb.copy(), depth.copy()
        rgb[outra] = 150
        depth[outra] = 0
        return rgb, depth

    # ---------- visibilidade: raios do alvo ate a camera contra as caixas vizinhas ----------
    def view_visibility(self, cam_pos, target_3d):
        return self.visibilidade_real(cam_pos, target_3d) if self.usar_visibilidade else 1.0

    def visibilidade_real(self, cam_pos, target_3d):
        if self.atual is None or len(self.caixas) < 2:
            return 1.0
        cam, c = np.asarray(cam_pos, float), np.asarray(target_3d, float)
        alvo = self.caixas[self.atual]
        h, topo = 0.5 * np.asarray(alvo["dims"], float), alvo["topo"]
        ray = (cam - c) / (np.linalg.norm(cam - c) + 1e-9)
        s = np.linspace(-0.8, 0.8, 5)
        if ray[2] > 0.87:  # quase de cima: a face observada e a tampa
            pts = np.array([[c[0] + a * h[0], c[1] + b * h[1], topo] for a in s for b in s])
        else:
            e = int(abs(ray[1]) > abs(ray[0]))  # face lateral voltada para a camera
            zs = np.linspace(TABLE_Z + 0.015, topo - 0.005, 5)
            pts = np.zeros((25, 3))
            pts[:, e] = c[e] + np.sign(ray[e]) * h[e]
            pts[:, 1 - e] = c[1 - e] + np.repeat(s, 5) * h[1 - e]
            pts[:, 2] = np.tile(zs, 5)
        livre = np.ones(len(pts), bool)
        dirs = cam - pts
        dirs[np.abs(dirs) < 1e-9] = 1e-9
        for j, o in enumerate(self.caixas):
            if j == self.atual:
                continue
            ho = 0.5 * np.asarray(o["dims"], float)
            lo = np.array([o["centro"][0] - ho[0], o["centro"][1] - ho[1], TABLE_Z])
            hi = np.array([o["centro"][0] + ho[0], o["centro"][1] + ho[1], o["topo"]])
            t1, t2 = (lo - pts) / dirs, (hi - pts) / dirs
            ent, sai = np.minimum(t1, t2).max(1), np.maximum(t1, t2).min(1)
            livre &= ~((ent <= sai) & (sai > 0) & (ent < 1))
        return float(livre.mean())

    def score_candidate(self, c, target_3d, sigma_min, kin_cost, visited_rays):
        """U = w_info * P_OCR * novidade * VISIBILIDADE + w_kin * ... + w_manip * ..."""
        total = super().score_candidate(c, target_3d, sigma_min, kin_cost, visited_rays)
        sem_info = self.w_kin * (1.0 - min(kin_cost / self.kin_ref, 1.0)) \
            + self.w_manip * min(sigma_min / self.sigma_ref, 1.0)
        return sem_info + (total - sem_info) * self.view_visibility(c.cam_pos, target_3d)

    # ---------- mapa ----------
    def mapear(self):
        self.atual, obs = None, []
        for guard in self.generate_grid_guard_poses():
            if rospy.is_shutdown():
                break
            if not self.move_joints_safe(guard.joint_values):
                continue
            rospy.sleep(0.3)
            rgb, depth = self.wait_for_frames()
            T, _ = self.lookup_transforms()
            for det, c3d, dims, normal in self.detect_workspace_targets(rgb, depth, T):
                topo = det.geometry.get("_box_top_z_est")
                if det.score < MAP_MIN_SCORE or det.label_name != "caixa" or topo is None \
                        or not MIN_TOP_Z < topo < 0.16:
                    continue
                c = np.asarray(c3d, float).copy()
                tampa = det.geometry.get("_box_center_xy_est")
                if tampa is not None and np.hypot(*(np.asarray(tampa) - c[:2])) < 0.04:
                    c[:2] = tampa
                obs.append(dict(c=c, dims=dims, topo=float(topo), normal=normal, geom=det.geometry, score=det.score))
        grupos = []
        for o in sorted(obs, key=lambda o: -o["score"]):
            gr = next((q for q in grupos if np.hypot(*(np.median([x["c"] for x in q], 0) - o["c"])[:2]) < MAP_MERGE_DIST), None)
            if gr is None:
                grupos.append([o])
            else:
                gr.append(o)
        self.caixas = [dict(centro=np.median([x["c"] for x in q], 0), dims=tuple(np.median([x["dims"] for x in q], 0)),
                            topo=float(np.median([x["topo"] for x in q])), normal=q[0]["normal"], geom=q[0]["geom"],
                            vistas=len(q), remedio=None, conf=0.0) for q in grupos]
        for n, c in enumerate(self.caixas):
            rospy.loginfo(f"[Mapa] caixa {n}: centro={np.round(c['centro'], 3)} dims={np.round(c['dims'], 3)} vistas={c['vistas']}")

    def _cena_vizinhas(self, atual):
        if self.scene is None:
            return
        for j in range(10):
            self.scene.remove_world_object(f"vizinha_{j}")
        for j, c in enumerate(self.caixas):
            if j == atual:
                continue
            p = PoseStamped()
            p.header.frame_id = self.base_frame
            p.pose.position.x, p.pose.position.y = float(c["centro"][0]), float(c["centro"][1])
            alt = max(c["topo"] - TABLE_Z, 0.03)
            p.pose.position.z = TABLE_Z + 0.5 * alt
            p.pose.orientation.w = 1.0
            self.scene.add_box(f"vizinha_{j}", p, size=(float(c["dims"][0]), float(c["dims"][1]), float(alt)))
        rospy.sleep(0.3)

    # ---------- inspecao de uma caixa ----------
    def inspecionar(self, n, log):
        cx = self.caixas[n]
        self.atual = n
        self.controller.reset()
        self.best_episode_ocr_conf, self.best_episode_drug = 0.0, None
        self.last_ocr_confidence, self.last_matched_drug = 0.0, None
        self._set_box_geometry(cx["geom"])
        self.estimated_label_normal = cx["normal"]
        alvo = np.asarray(cx["centro"], np.float32)
        self._cena_vizinhas(n)
        self.sync_target_box_in_moveit(alvo, cx["dims"])
        if not self.lock_gaze_and_reconfigure_arm(alvo) or \
                not self.gaze_locked_cartesian_approach(alvo, stop_height_above_target=0.26):
            rospy.logwarn(f"[Caixa {n}] nao consegui aproximar a camera")
            return None
        T, _ = self.lookup_transforms()
        visitadas = [T[:3, 3].copy()]
        rospy.loginfo(f"[Caixa {n}] visibilidade da vista atual: {self.visibilidade_real(T[:3, 3], alvo):.0%}")
        dec = self.observe_and_decide(step_idx=10 * (n + 1), target_3d=alvo)
        log.append(asdict(dec))
        if not self._is_ocr_confident(dec):
            self._ep["nbv_acionado"] = True
            alvo, _ = self.run_frontal_nbv_inspection(alvo, visitadas, 10 * (n + 1) + 1, log)
        cx["conf"] = float(self.best_episode_ocr_conf)
        cx["remedio"] = self.best_episode_drug if cx["conf"] >= self.ocr_conf_thresh else None
        rospy.loginfo(f"[Caixa {n}] leitura: {self.best_episode_drug} (conf={cx['conf']:.2f}) -> {cx['remedio'] or 'NAO CONFIRMADA'}")
        return alvo

    def _run_episode_body(self):
        self.best_episode_ocr_conf, self.best_episode_drug = 0.0, None
        self.atual, self.caixas, log = None, [], []
        self._cena_vizinhas(None)
        self.set_gripper(open_gripper=False)
        if not self.go_to_home_ready_pose() and not self.go_to_home_ready_pose():
            rospy.logerr("[Home] falhou duas vezes")
            return
        rospy.loginfo("\n========== MAPEANDO TODAS AS CAIXAS ==========")
        self.mapear()
        self._ep["detectou"] = bool(self.caixas)
        self._ep["n_caixas"] = len(self.caixas)
        self.go_to_home_ready_pose()
        achou = False
        for n in sorted(range(len(self.caixas)), key=lambda k: -self.caixas[k]["vistas"]):
            rospy.loginfo(f"\n========== INSPECIONANDO CAIXA {n} (procurando {self.alvo}) ==========")
            pos = self.inspecionar(n, log)
            if pos is not None and self.caixas[n]["remedio"] == self.alvo:
                achou = True
                rospy.loginfo(f"[ALVO] {self.alvo} encontrado na caixa {n}")
                self._grasp_place_return(*[float(v) for v in pos])
                break
            self.go_to_home_ready_pose()
        if not achou:
            rospy.logwarn(f"[Encerrado] {self.alvo} nao confirmado em nenhuma caixa; nada foi pego.")
            self.best_episode_ocr_conf, self.best_episode_drug = 0.0, None
            self._ep["voltou_home"] = bool(self.go_to_home_ready_pose())
        self._ep["alvo_encontrado"] = achou
        self._ep["mapa"] = [dict(centro=[round(float(v), 3) for v in c["centro"]], remedio=c["remedio"],
                                 conf=round(c["conf"], 2)) for c in self.caixas]
        self.atual = None
        with open(cfg.NBV_OUTPUT_DIR / "multi_caixas.json", "w", encoding="utf-8") as f:
            json.dump(dict(resultado=self._ep, vistas=log), f, indent=2, ensure_ascii=False)
        rospy.loginfo(f"[RESULTADO] {self._ep}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(add_help=False)
    ap.add_argument("--alvo", default=ALVO)
    a, resto = ap.parse_known_args()
    ALVO = a.alvo.upper()
    if not any(x.startswith("--max-nbv-views") for x in resto):
        resto += ["--max-nbv-views", "4"]
    sys.argv = [sys.argv[0]] + resto
    g.GazeboNBVRunner = MultiBoxRunner
    g.main()
