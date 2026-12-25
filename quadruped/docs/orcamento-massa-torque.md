# Orçamento de massa e torque

Cálculo reproduzível: `python tools/orcamento.py` (a partir de `quadruped/`).
Saída registrada em 2026-12-24 com os parâmetros de `sim/config.py`.

## Massa

| Item | Massa |
|---|---|
| 4 pernas Perfect Leg (154 g cada, upstream) | 616 g |
| Chassi impresso PLA sem tampa (STL medido: 110,7 cm³ → ~117 g impresso) | 120 g |
| Bateria LiPo 2S 850 mAh | 55 g |
| ESP32 + driver TTL + regulador 6 V | 45 g |
| Cabos, conectores, parafusos, inserts | 40 g |
| Margem | 20 g |
| **Total** | **896 g** |

As pernas são 69% da massa. Não há como o robô ser leve: o corpo inteiro
precisa caber em ~280 g, e é isso que o chassi projetado faz
(190×116×48 mm, bulkheads em x=±70 mm, eixo roll a 190 mm do solo em pé,
pés em y=±82 mm).

## Torque estático (Jacobiano da IK, pé sob o quadril)

Servo SCS0009: nominal **0,0735 N·m** (0,75 kgf·cm),
stall **0,2256 N·m** (2,3 kgf·cm). Postura: altura 190 mm,
ângulos roll/pitch/knee = 1,2° / −29,9° / 49,4°.

| Situação | roll | pitch | knee |
|---|---|---|---|
| Em pé, 4 apoios (2,20 N/perna) | 0,053 (0,72× nom.) | ~0 | **0,092 (1,25× nom., 0,41× stall)** |
| Marcha lenta, 3 apoios | 0,070 (0,96× nom.) | ~0 | **0,122 (1,66× nom., 0,54× stall)** |
| Trote ideal, 2 apoios | 0,105 (1,43× nom.) | ~0 | **0,184 (2,50× nom., 0,81× stall)** |

## Leitura honesta

- **O servo é o gargalo, e o joelho é a junta crítica.** Mesmo parado,
  o joelho já trabalha a 1,25× o torque nominal. Em trote, 2,5× o nominal
  e 81% do stall só no estático — a simulação confirma: torque de pico
  saturado no stall e **54% do tempo acima do nominal** no trote a
  0,12 m/s (ver `sim/results/validacao.json`).
- A altura de postura é a alavanca principal: baixar para 160 mm leva o
  joelho a **1,26× o stall** no trote (não anda); 190 mm é o compromisso
  adotado; 200 mm daria 0,56× stall mas deixa a perna quase esticada
  (sem margem para passo/obstáculo).
- Conclusão prática: o quadrúpede **anda em simulação** com o limite de
  stall, mas no hardware real o SCS0009 vai operar acima do nominal de
  forma contínua no joelho — espere aquecimento, queda de torque e vida
  útil curta. Mitigações, em ordem de custo: (1) marcha lenta com
  3 apoios (crawl) em vez de trote; (2) reduzir massa do corpo/bateria;
  (3) trocar os servos do joelho por um modelo maior (exige redesenhar
  o housing); (4) mola de assistência no joelho.
- O pitch fica ~0 no estático porque o pé está sob o eixo do quadril;
  em marcha ele aparece nas acelerações (pico na sim: ver validação).
