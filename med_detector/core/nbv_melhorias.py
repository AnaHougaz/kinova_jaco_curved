"""
Melhorias para core/gazebo_nbv_node.py (Jaco j2n6s300, eye-in-hand).
Os metodos abaixo sao pensados para ficar dentro da classe do no.
Todos os parametros numericos sao PONTOS DE PARTIDA: calibre no seu robo.
"""
from collections import namedtuple
from typing import List, Optional, Sequence, Tuple

import numpy as np
import rospy
from scipy.spatial.transform import Rotation

ViewCand = namedtuple("ViewCand", "cam_pos quat theta_deg dist roll_off_deg")


def wrap_pi(a):
    return (np.asarray(a) + np.pi) % (2.0 * np.pi) - np.pi


class NBVMelhorias:
    # ------------------------------------------------------------------
    # Parametros (chame self.init_nbv_params() no __init__ do no)
    # ------------------------------------------------------------------
    def init_nbv_params(self):
        self._jinfo = None
        self.char_len = 0.30          # m: converte rad/s em "m/s equivalente" no J
        self.sigma_hard = 0.02        # rejeita abaixo disso   (CALIBRAR, ver calibrate_sigma)
        self.sigma_soft = 0.05        # penaliza abaixo disso  (CALIBRAR)
        self.sigma_ref = 0.10         # sigma_min que ja conta como "saudavel" no score
        self.limit_hard = 0.14        # rad de margem do batente (igual ao seu)
        self.limit_soft = 0.35        # rad (igual ao seu)
        self.joint_w = np.array([2.0, 2.0, 1.5, 1.0, 1.0, 0.8])  # ombro pesa mais que punho
        self.w_limit = 1.5
        self.w_sing = 2.0
        self.kin_ref = 6.0            # custo cinematico que zera o termo kin do score
        self.w_info, self.w_kin, self.w_manip = 1.0, 0.3, 0.3
        self.switch_margin = 0.05     # histerese: so troca de vista se ganhar esta margem

    # ------------------------------------------------------------------
    # 1) Manipulabilidade e filtro de IK
    # ------------------------------------------------------------------
    def _joint_info(self):
        """[(low, high, continua?)] por junta ativa, calculado uma vez."""
        if self._jinfo is None:
            info = []
            for name in self.move_group.get_active_joints():
                j = self.robot_commander.get_joint(name)
                low, high = float(j.min_bound()), float(j.max_bound())
                cont = (not (np.isfinite(low) and np.isfinite(high))) or (high - low) >= 6.20
                info.append((low, high, cont))
            self._jinfo = info
        return self._jinfo

    def jacobian_metrics(self, q: Sequence[float]) -> Tuple[float, float]:
        """(sigma_min, numero de condicao) da Jacobiana 6xN com linhas angulares
        escaladas por char_len, para que m e rad tenham peso comparavel.
        MoveIt devolve linear nas linhas 0-2 e angular nas 3-5."""
        J = np.asarray(self.move_group.get_jacobian_matrix([float(v) for v in q]), dtype=np.float64)
        J[3:, :] *= self.char_len
        s = np.linalg.svd(J, compute_uv=False)
        return float(s[-1]), float(s[0] / max(s[-1], 1e-9))

    def calibrate_sigma(self, n: int = 2000):
        """Rode uma vez e use os percentis para escolher sigma_hard/soft/ref."""
        vals = [self.jacobian_metrics(self.move_group.get_random_joint_values())[0] for _ in range(n)]
        p = np.percentile(vals, [1, 5, 25, 50, 75, 95])
        rospy.loginfo("sigma_min percentis [1,5,25,50,75,95]: %s", np.round(p, 4))
        return p

    def evaluate_ik_anti_contortion(
        self, ik_joints: Sequence[float], ref_joints: Sequence[float]
    ) -> Tuple[bool, float, float, np.ndarray]:
        """Retorna (ok, sigma_min, custo, q_ajustado).
        ATENCAO: agora devolve 4 valores. Execute q_ajustado, nao ik_joints."""
        q = np.asarray(ik_joints, dtype=np.float64)
        q_ref = np.asarray(ref_joints, dtype=np.float64)
        info = self._joint_info()
        cont = np.array([c for _, _, c in info])

        # Juntas continuas: usa a representacao equivalente mais proxima da
        # referencia. Evita giro de 360 por causa de q vs q+2pi.
        q = np.where(cont, q_ref + wrap_pi(q - q_ref), q)

        limit_pen = 0.0
        for val, (low, high, c) in zip(q, info):
            if c:
                continue
            margin = min(val - low, high - val)
            if margin < self.limit_hard:
                return False, 0.0, float("inf"), q
            limit_pen += (max(0.0, self.limit_soft - margin) / self.limit_soft) ** 2

        sigma, _cond = self.jacobian_metrics(q)
        if sigma < self.sigma_hard:
            return False, sigma, float("inf"), q
        sing_pen = (max(0.0, self.sigma_soft - sigma) / self.sigma_soft) ** 2

        dq = np.abs(q - q_ref)
        jump = float(self.joint_w @ dq + 1.3 * np.max(self.joint_w * dq))
        cost = jump + self.w_limit * limit_pen + self.w_sing * sing_pen
        return True, sigma, cost, q

    # ------------------------------------------------------------------
    # 2) Vistas candidatas em cone em torno da normal do rotulo
    # ------------------------------------------------------------------
    @staticmethod
    def look_at_quat(cam_pos, target, roll_deg=0.0, up=(0.0, 0.0, 1.0)) -> np.ndarray:
        """Quaternion (x,y,z,w) da camera OPTICA (z para frente, x direita, y baixo)
        olhando para target. Para o link do punho, multiplique pela
        transformacao fixa da calibracao hand-eye (T_ee_cam)."""
        z = np.asarray(target, float) - np.asarray(cam_pos, float)
        z /= np.linalg.norm(z) + 1e-9
        up = np.asarray(up, float)
        y = -(up - np.dot(up, z) * z)            # y da imagem aponta para baixo
        if np.linalg.norm(y) < 1e-6:
            y = np.array([0.0, 1.0, 0.0])
        y /= np.linalg.norm(y)
        x = np.cross(y, z)
        R = np.column_stack([x, y, z]) @ Rotation.from_euler("z", roll_deg, degrees=True).as_matrix()
        return Rotation.from_matrix(R).as_quat()

    def generate_cone_candidates(
        self,
        target_3d: Sequence[float],
        label_normal: Sequence[float],        # unitaria, apontando PARA FORA do rotulo
        dists=(0.36, 0.42, 0.48),
        thetas_deg=(20.0, 35.0, 50.0, 70.0),        # angulo de incidencia vs normal
        n_phi: int = 8,
        roll_offsets_deg=(-30.0, 0.0, 30.0),  # em torno do "texto em pe"
    ) -> List[ViewCand]:
        tgt = np.asarray(target_3d, float)
        n = np.asarray(label_normal, float)
        n /= np.linalg.norm(n) + 1e-9
        a = np.array([0.0, 0.0, 1.0]) if abs(n[2]) < 0.9 else np.array([1.0, 0.0, 0.0])
        u = np.cross(n, a)
        u /= np.linalg.norm(u)
        v = np.cross(n, u)

        out = []
        for th in thetas_deg:
            for ph in np.linspace(0.0, 2.0 * np.pi, n_phi, endpoint=False):
                d_dir = np.cos(np.radians(th)) * n + np.sin(np.radians(th)) * (np.cos(ph) * u + np.sin(ph) * v)
                for dist in dists:
                    cam = tgt + dist * d_dir
                    for r in roll_offsets_deg:
                        out.append(ViewCand(cam, self.look_at_quat(cam, tgt, r), th, dist, r))
        return out

    # ------------------------------------------------------------------
    # 3) Pontuacao
    # ------------------------------------------------------------------
    @staticmethod
    def ocr_prior(theta_deg: float, dist: float, d_opt: float = 0.40, s_d: float = 0.06) -> float:
        """Probabilidade a priori de OCR ok. Forma ainda heuristica (cos^2 x gaussiana).
        Distancia ajustada ao loop de 5 episodios no cenario 'lado': vistas a 0.36-0.42 m
        leram 0.90 (4/4); a 0.48 m leram 0.00 (2/2). Com s_d=0.10 a 0.48 m ainda pesava 0.84
        e o NBV a escolhia; com d_opt=0.40, s_d=0.06 pesa 0.41."""
        ang = max(np.cos(np.radians(theta_deg)), 0.0) ** 2
        return float(ang * np.exp(-0.5 * ((dist - d_opt) / s_d) ** 2))

    def score_candidate(
        self, c: ViewCand, target_3d, sigma_min: float, kin_cost: float,
        visited_rays: Sequence[np.ndarray],
    ) -> float:
        """Todos os termos em [0,1] antes de pesar, para os pesos terem sentido."""
        ray = np.asarray(c.cam_pos, float) - np.asarray(target_3d, float)
        ray /= np.linalg.norm(ray) + 1e-9
        min_sep = min(float(np.arccos(np.clip(np.dot(ray, vr), -1.0, 1.0))) for vr in visited_rays) \
            if visited_rays else 0.8
        novelty = 1.0 - np.exp(-min_sep / 0.35)
        info = self.ocr_prior(c.theta_deg, c.dist) * (0.5 + 0.5 * novelty)
        kin = 1.0 - min(kin_cost / self.kin_ref, 1.0)
        manip = min(sigma_min / self.sigma_ref, 1.0)       # satura: mais que o saudavel nao ganha
        return self.w_info * info + self.w_kin * kin + self.w_manip * manip

    def should_switch_view(self, new_utility: float, current_utility: Optional[float]) -> bool:
        """Histerese: evita oscilar entre duas vistas parecidas."""
        return current_utility is None or new_utility > current_utility + self.switch_margin
