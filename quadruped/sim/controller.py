"""Controlador: IK analítica + marcha trote + PD de torque com limite do servo."""
import math
import numpy as np
from .config import (LEGS, HIP_Y, FOOT_Y, STANCE_HEIGHT, TORQUE_STALL)
from .kinematics import ik

PHASE = {"FL": 0.0, "RR": 0.0, "FR": 0.5, "RL": 0.5}  # pares diagonais


class TrotController:
    def __init__(self, model, freq=2.2, step_height=0.025, kp=18.0, kd=0.22, duty=0.70, k_height=0.6, k_roll=-0.08, k_pitch=0.0):
        self.freq = freq
        self.step_height = step_height
        self.kp, self.kd = kp, kd
        self.duty = duty
        self.k_height, self.k_roll, self.k_pitch = k_height, k_roll, k_pitch
        self.feedback = np.zeros(3)  # dx, dy, dz aplicados a todos os pés
        self.joint_ids = {}
        import mujoco
        for name, _, _ in LEGS:
            for j in ("roll", "pitch", "knee"):
                self.joint_ids[(name, j)] = mujoco.mj_name2id(
                    model, mujoco.mjtObj.mjOBJ_JOINT, f"{name}_{j}")
        self.act_ids = {}
        for name, _, _ in LEGS:
            for j in ("roll", "pitch", "knee"):
                self.act_ids[(name, j)] = mujoco.mj_name2id(
                    model, mujoco.mjtObj.mjOBJ_ACTUATOR, f"{name}_{j}")

    def nominal_foot(self, name, side):
        return np.array([0.0, side * (FOOT_Y - HIP_Y), -STANCE_HEIGHT])

    def foot_target(self, name, side, hip_x, t, cmd):
        """Alvo do pé relativo à origem do hip roll."""
        vx, vy, wz = cmd
        p = self.nominal_foot(name, side)
        speed = math.hypot(vx, vy) + abs(wz) * 0.09
        if speed < 1e-4:
            return p
        # velocidade do ponto nominal do pé no corpo (inclui rotação)
        foot_world_y = side * FOOT_Y
        v = np.array([vx - wz * foot_world_y, vy + wz * hip_x])
        stride = v * self.duty / self.freq  # varredura no apoio à velocidade do corpo
        phase = (t * self.freq + PHASE[name]) % 1.0
        if phase < self.duty:           # apoio: pé varre para trás
            u = phase / self.duty
            off = stride * (0.5 - u)
            lift = 0.0
        else:                           # balanço: volta levantando
            u = (phase - self.duty) / (1.0 - self.duty)
            off = stride * (-0.5 + u)
            lift = self.step_height * math.sin(math.pi * u)
        p = p + np.array([off[0], off[1], lift])
        return p

    def desired_q(self, t, cmd, R=None):
        # R: rotação corpo->mundo. Os alvos dos pés são definidos num referencial
        # nivelado (alinhado à gravidade) e trazidos ao corpo: é a compensação
        # de atitude que mantém os pés sob o corpo quando ele inclina.
        q = {}
        for name, side, hip_x in LEGS:
            p = self.foot_target(name, side, hip_x, t, cmd) + self.feedback
            if R is not None:
                p = R.T @ p
            try:
                q[name] = ik(side, tuple(p))
            except ValueError:
                # corpo muito inclinado: projeta o alvo para dentro do alcance
                p = np.array([np.clip(p[0], -0.06, 0.06),
                              side * max(abs(p[1]), 0.03), min(p[2], -0.13)])
                n = np.linalg.norm(p)
                if n > 0.20:
                    p = p * (0.20 / n)
                q[name] = ik(side, tuple(p))
        return q

    def apply(self, model, data, t, cmd):
        """Escreve torques PD (limitados ao stall) em data.ctrl."""
        import mujoco
        from .config import STANCE_HEIGHT
        w, x, y, z = data.qpos[3:7]
        roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
        pitch = math.asin(max(-1, min(1, 2 * (w * y - z * x))))
        # corpo baixo -> estende as pernas (dz negativo); inclinado -> desloca pés
        self.feedback = np.array([
            -self.k_pitch * pitch,
            -self.k_roll * roll,
            -self.k_height * ((STANCE_HEIGHT + 0.012) - data.qpos[2]),
        ])
        R = np.zeros(9)
        mujoco.mju_quat2Mat(R, data.qpos[3:7])
        qdes = self.desired_q(t, cmd, R.reshape(3, 3))
        for name, _, _ in LEGS:
            for i, j in enumerate(("roll", "pitch", "knee")):
                jid = self.joint_ids[(name, j)]
                q = data.qpos[model.jnt_qposadr[jid]]
                qd = data.qvel[model.jnt_dofadr[jid]]
                tau = self.kp * (qdes[name][i] - q) - self.kd * qd
                tau = max(-TORQUE_STALL, min(TORQUE_STALL, tau))
                data.ctrl[self.act_ids[(name, j)]] = tau
