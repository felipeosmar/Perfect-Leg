# Quadrúpede Perfect Leg — corpo + simulação

Corpo quadrúpede e ambiente de simulação completa construídos sobre a
perna open source [Perfect Leg](https://github.com/Nikolay-Tyulkin/Perfect-Leg)
de Nikolay Tyulkin (hardware CERN-OHL-W-2.0, documentação CC BY-SA 4.0;
este diretório segue as mesmas licenças). O upstream entrega só a perna;
aqui estão o chassi para 4 pernas (2 esquerdas + 2 direitas), o orçamento
de massa/torque e uma simulação MuJoCo validada com controlador de trote.

## O que foi projetado

- **Chassi** (`cad/chassi.scad`, STL em `cad/chassi.stl` + `cad/tampa.stl`):
  peça única PLA 190×116×48 mm (cabe em mesa 220×220), bulkheads
  transversais em x=±70 mm com rebaixo Ø26 mm e 4 furos M3 no padrão
  medido do disco ICR-007 (quadrado de 8,49 mm), bandeja para LiPo 2S
  850 mAh, postes para ESP32, rasgos laterais para o barramento TTL.
  Massa impressa estimada ~117 g (volume do STL: 110,7 cm³).
  Sem OpenSCAD no ambiente de construção, o STL foi gerado via
  Python/trimesh+manifold a partir dos mesmos parâmetros do `.scad`.
- **Postura**: eixo hip roll a 190 mm do solo, pés em y=±82 mm — altura
  escolhida pelo orçamento de torque (ver `docs/orcamento-massa-torque.md`).
- **Massa total estimada: 896 g** (616 g só de pernas).

## O limite que manda no projeto

O servo FEETECH SCS0009 (nominal 0,75 kgf·cm, stall 2,3 kgf·cm) é o
gargalo: o joelho já passa do nominal parado (1,25×) e chega a 2,5× o
nominal / 81% do stall no trote estático. A simulação anda usando o
limite de stall, com 54% do tempo acima do nominal. No hardware, trate
trote como demonstração curta e marcha lenta (3 apoios) como regime;
detalhes e mitigações em `docs/orcamento-massa-torque.md`.

## Simulação (MuJoCo)

```bash
cd quadruped
python3 -m venv .venv && .venv/bin/pip install mujoco numpy matplotlib pillow
.venv/bin/python -m sim.build_model          # gera MJCF + URDF
.venv/bin/python -m sim.tests.test_kinematics  # IK/FK: erro < 1 mm
.venv/bin/python -m sim.run --vx 0.12 --duration 10          # headless + métricas
.venv/bin/python -m sim.run --vx 0.12 --obstacles --duration 12
.venv/bin/python -m sim.run --vx 0.12 --viewer               # janela interativa
.venv/bin/python -m sim.validate             # validação completa + gráficos
```

Modelo: 12 juntas atuadas com limite de força no stall do SCS0009,
massas derivadas dos 154 g/perna, contato pé-solo com atrito, IMU
(acelerômetro/giroscópio/quat) e sensores de posição/velocidade das
juntas. Controlador: IK analítica 3 DoF + trote diagonal
(duty 0,70, 2,2 Hz) com comandos vx/vy/yaw-rate, compensação de atitude
e realimentação de altura/roll nos alvos dos pés. URDF equivalente em
`sim/urdf/` para ROS 2/Gazebo.

### Validação executada (2026-12-24, `sim/results/validacao.json`)

| Cenário | Resultado |
|---|---|
| Parado 3 s | estável, deriva 1 mm, roll RMS 0,0° |
| Trote plano vx=0,12, 10 s | **1,33 m, sem cair**, roll RMS 2,0°, pitch RMS 1,6° |
| Trote plano vx=0,15, 10 s | 1,57 m, sem cair, roll RMS 2,3° |
| Obstáculos vx=0,12, 12 s | atravessa as lombadas (12/20 mm), **cai no degrau de 30 mm** aos 8,2 s após 1,32 m |

Torque no trote: pico saturado no stall (0,226 N·m), p95 também no
stall, 54% do tempo acima do nominal. Frames offscreen não renderizam
neste ambiente (sem OpenGL/EGL/OSMesa); a evidência visual são os
gráficos em `sim/results/` (`trote_plano.png`, `postura_3d.png`).
Comando lateral (vy) e yaw existem no controlador, mas não foram
validados a ponto de recomendar: yaw a 0,3 rad/s cai em ~6,5 s.

## Imprimir e montar (hardware real)

1. Imprima 2 pernas esquerdas + 2 direitas pelo guia upstream
   (plates 1–2 ×2), monte com os 12 servos SCS0009 zerados em 511 ticks.
2. Imprima `cad/chassi.stl` em PLA (base para baixo; bulkheads podem
   pedir suporte leve). Tampa opcional (`cad/tampa.stl`, +~40 g — o
   orçamento de massa **não** a inclui).
3. Parafuse cada perna pelo disco ICR-007 no bulkhead (4× M3 nos
   inserts), confira a orientação do housing antes de apertar
   (ver `docs/interface-perna.md`, item "assumido" nº 1).
4. Eletrônica: ESP32 + driver TTL (half-duplex) para o barramento dos
   12 servos em daisy-chain, regulador 6 V com corrente para 12 servos
   (dimensione pelo stall simultâneo; na prática, limite no firmware),
   LiPo 2S 850 mAh. BOM adicional estimada além das 4 pernas:
   chassi impresso, bateria, ESP32, driver, regulador, cabos JST,
   parafusos/inserts — ordem de US$ 40–70 sem frete/impostos.
5. Firmware: porte `sim/kinematics.py` + `sim/controller.py`
   (a marcha e os ganhos validados são o ponto de partida; feche malha
   com o feedback de posição/corrente dos servos e um IMU no corpo).

## Push para o fork (quando autorizado)

Este trabalho está na branch local `quadruped-body-sim`, com remote
`fork` já configurado para `https://github.com/felipeosmar/Perfect-Leg.git`
(nenhum push foi feito). Para publicar:

```bash
git push fork quadruped-body-sim
```
