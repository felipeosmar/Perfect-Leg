"""Orçamento de massa e torque reproduzível (ver docs/orcamento-massa-torque.md).

Uso: python tools/orcamento.py   (a partir de quadruped/)
"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import numpy as np
from sim.config import (LEG_MASS, BODY_MASS, TOTAL_MASS, HIP_Y, FOOT_Y,
                        STANCE_HEIGHT, TORQUE_RATED, TORQUE_STALL)
from sim.kinematics import fk, ik

G = 9.81
KGFCM = 0.0980665

MASSAS = [
    ("4 pernas Perfect Leg (154 g cada)", 4 * LEG_MASS),
    ("Chassi impresso PLA (sem tampa; STL medido ~117 g)", 0.120),
    ("Bateria LiPo 2S 850 mAh", 0.055),
    ("ESP32 + driver TTL + regulador 6 V", 0.045),
    ("Cabos, conectores, parafusos, inserts", 0.040),
    ("Margem", 0.020),
]


def torques_estaticos(n_apoio, altura=STANCE_HEIGHT, offset=FOOT_Y - HIP_Y):
    q = np.array(ik(1, (0.0, offset, -altura)))
    J = np.zeros((3, 3))
    for i in range(3):
        dq = np.zeros(3); dq[i] = 1e-6
        J[:, i] = (np.array(fk(1, *(q + dq))) - np.array(fk(1, *(q - dq)))) / 2e-6
    F = np.array([0, 0, TOTAL_MASS * G / n_apoio])
    return J.T @ F, q


def main():
    print("== Massa ==")
    for nome, m in MASSAS:
        print(f"{nome:48s} {m*1000:6.0f} g")
    print(f"{'TOTAL (config.BODY_MASS + pernas)':48s} {TOTAL_MASS*1000:6.0f} g")
    assert abs(sum(m for _, m in MASSAS) - TOTAL_MASS) < 0.002
    print(f"\nCarga estática por perna (4 apoios): {TOTAL_MASS*G/4:.2f} N "
          f"({TOTAL_MASS/4*1000:.0f} g)")
    print(f"Servo SCS0009: nominal {TORQUE_RATED:.4f} N·m "
          f"({TORQUE_RATED/KGFCM:.2f} kgf·cm), stall {TORQUE_STALL:.4f} N·m "
          f"({TORQUE_STALL/KGFCM:.2f} kgf·cm)")
    for n, rotulo in [(4, "em pé, 4 apoios"), (3, "marcha lenta, 3 apoios"),
                      (2, "trote ideal, 2 apoios")]:
        tau, q = torques_estaticos(n)
        print(f"\n{rotulo}: ângulos roll/pitch/knee = "
              f"{[round(math.degrees(a),1) for a in q]}°")
        for nome, t in zip(("roll", "pitch", "knee"), tau):
            print(f"  {nome:5s} {t:+.3f} N·m  ({t/KGFCM:+.2f} kgf·cm)  "
                  f"= {abs(t)/TORQUE_RATED:.2f}× nominal, {abs(t)/TORQUE_STALL:.2f}× stall")
    print("\nSensibilidade do torque de joelho (trote, 2 apoios) à altura:")
    for h in (0.16, 0.175, 0.19, 0.20):
        tau, _ = torques_estaticos(2, altura=h)
        print(f"  altura {h*1000:.0f} mm: knee {tau[2]:.3f} N·m "
              f"({abs(tau[2])/TORQUE_STALL:.2f}× stall)")


if __name__ == "__main__":
    main()
