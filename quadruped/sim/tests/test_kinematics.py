"""Teste unitário IK/FK: erro de ida e volta < 1 mm numa grade de alvos.
Rodar: python -m sim.tests.test_kinematics  (ou pytest sim/tests/)
"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", ".."))
from sim.kinematics import fk, ik


def test_ik_fk_roundtrip():
    worst = 0.0
    n = 0
    for side in (1, -1):
        for x in (-0.05, -0.025, 0.0, 0.025, 0.05):
            for dy in (0.0, 0.02, 0.04):
                for h in (0.13, 0.155, 0.18, 0.195):
                    p = (x, side * (0.015 + dy), -h)
                    try:
                        q = ik(side, p)
                    except ValueError:
                        continue
                    err = math.dist(p, fk(side, *q))
                    worst = max(worst, err)
                    n += 1
                    assert err < 0.001, f"side={side} p={p} err={err*1000:.3f} mm"
    print(f"OK: {n} alvos, pior erro {worst*1000:.4f} mm (< 1 mm)")


def test_out_of_reach():
    try:
        ik(1, (0.0, 0.03, -0.30))
    except ValueError:
        print("OK: alvo fora do alcance levanta ValueError")
        return
    raise AssertionError("deveria ter levantado ValueError")


if __name__ == "__main__":
    test_ik_fk_roundtrip()
    test_out_of_reach()
