"""Cinemática direta/inversa analítica da perna 3 DoF.

Convenção (igual à do MJCF/URDF):
- Origem no eixo hip roll; x para frente, y para a esquerda, z para cima.
- Junta roll: rotação em torno de x. O plano do hip pitch fica deslocado
  lateralmente de `side * HIP_LATERAL_OFFSET` após o roll.
- Juntas pitch/knee: rotação em torno de y (regra da mão direita).
  Com ângulos zero a perna aponta para baixo (-z), reta.
  Ângulo pitch positivo gira a coxa para trás (-x); knee positivo dobra
  a canela para trás em relação à coxa (joelho para frente).
"""
import math
from .config import L1, L2, HIP_LATERAL_OFFSET


def fk(side, q_roll, q_pitch, q_knee):
    """Posição do pé [m] relativa à origem do hip roll."""
    # plano sagital: ângulo a partir da vertical para baixo, positivo p/ frente
    a1 = -q_pitch
    a2 = -(q_pitch + q_knee)
    x = L1 * math.sin(a1) + L2 * math.sin(a2)
    h = L1 * math.cos(a1) + L2 * math.cos(a2)  # profundidade abaixo do hip pitch
    d = side * HIP_LATERAL_OFFSET
    # Rx(q_roll) aplicado a (x, d, -h)
    y = d * math.cos(q_roll) + h * math.sin(q_roll)
    z = d * math.sin(q_roll) - h * math.cos(q_roll)
    return (x, y, z)


def ik(side, p, knee_forward=True):
    """Ângulos (roll, pitch, knee) para o pé em p=(x,y,z) [m].

    Levanta ValueError se o alvo estiver fora do alcance.
    """
    x, y, z = p
    d = side * HIP_LATERAL_OFFSET
    r2 = y * y + z * z
    if r2 < d * d:
        raise ValueError("alvo dentro do cilindro morto do offset lateral")
    h = math.sqrt(r2 - d * d)
    # (y,z) = Rx(q) aplicado a (d,-h): resolve o ângulo
    q_roll = math.atan2(z, y) - math.atan2(-h, d)
    # normaliza para [-pi, pi]
    q_roll = (q_roll + math.pi) % (2 * math.pi) - math.pi

    dist2 = x * x + h * h
    dist = math.sqrt(dist2)
    if dist > L1 + L2 - 1e-9 or dist < abs(L2 - L1) + 1e-9:
        raise ValueError(f"alvo fora do alcance: {dist:.4f} m (máx {L1+L2:.4f})")
    cos_knee = (dist2 - L1 * L1 - L2 * L2) / (2 * L1 * L2)
    cos_knee = max(-1.0, min(1.0, cos_knee))
    # ângulo interno entre coxa e canela; knee_forward => canela dobra p/ trás
    bend = math.acos(cos_knee)  # desvio da reta: 0 = perna esticada
    a_target = math.atan2(x, h)           # direção do alvo a partir da vertical
    a_offset = math.acos(max(-1.0, min(1.0, (L1 * L1 + dist2 - L2 * L2) / (2 * L1 * dist))))
    if knee_forward:
        a1 = a_target + a_offset          # coxa inclinada p/ frente, joelho à frente
        a2 = a1 - bend
    else:
        a1 = a_target - a_offset
        a2 = a1 + bend
    q_pitch = -a1
    q_knee = -(a2 - a1)
    return (q_roll, q_pitch, q_knee)
