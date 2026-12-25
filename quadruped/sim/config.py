"""Parâmetros compartilhados do quadrúpede Perfect Leg (SI)."""
import math

# Perna (upstream, README/BOM)
L1 = 0.0838          # hip pitch -> joelho [m]
L2 = 0.1250          # joelho -> ponta [m]
LEG_MASS = 0.154     # kg por perna montada
HIP_LATERAL_OFFSET = 0.020  # eixo roll -> plano do hip pitch [m] (assumido, ver docs)

# Servo FEETECH SCS0009
TORQUE_RATED = 0.75 * 0.0980665   # 0,75 kgf·cm = 0,0735 N·m
TORQUE_STALL = 2.3 * 0.0980665    # 2,3 kgf·cm  = 0,2256 N·m

# Corpo projetado (quadruped/cad)
BODY_LENGTH = 0.190
BODY_WIDTH = 0.116
BODY_HEIGHT = 0.048
BODY_MASS = 0.280    # chassi impresso + bateria 2S + ESP32/driver/cabos (orçamento)
HIP_X = 0.070        # quadris em x = ±HIP_X
HIP_Y = 0.058        # eixos roll em y = ±HIP_Y
STANCE_HEIGHT = 0.190  # altura do eixo roll sobre o solo em pé
FOOT_Y = 0.082       # pés em y = ±FOOT_Y (relativo ao centro)

TOTAL_MASS = BODY_MASS + 4 * LEG_MASS

LEGS = [  # nome, sinal lateral (+1 esquerda/+y, -1 direita), x do quadril
    ("FL", +1, +HIP_X),
    ("FR", -1, +HIP_X),
    ("RL", +1, -HIP_X),
    ("RR", -1, -HIP_X),
]
