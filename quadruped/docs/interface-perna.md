# Interface da perna Perfect Leg — o que foi medido e o que foi assumido

Medições feitas nos STL do clone (trimesh, seções transversais) e no
README/BOM/ASSEMBLY upstream. STEP não foi parseado (sem kernel CAD no
ambiente); os STL são watertight e bastaram para a interface.

## Medido no CAD (STL)

| Peça | Dimensões (extents) | Observação |
|---|---|---|
| ICR-007 Hip joint (disco) | Ø24,72 × 24,73 × 6,0 mm | interface de montagem, ver abaixo |
| ICR-014/015 Thurl (housing do servo roll) | 38,45 × 28,99 × 39,0 mm | volume 16,4 cm³ |
| ICR-013 Thurl joint L/R | 61,99 × 48,0 × 39,99 mm | volume 14,0 cm³ |
| ICR-001 Hip L/R | 106,78 × 40,45 × 42,9 mm | volume 35,4 cm³ |
| ICR-003 Shin | 132,5 × 14,99 × 9,0 mm | origem no joelho, ponta em x=-125 mm |
| ICR-010 Shin case | 116,49 × 14,35 × 6,75 mm | |
| ICR-004 Motor pulley | Ø25 × 14,1 mm | polia do cabo do joelho |

### Padrão de furos do disco ICR-007 (seção em z=3 mm)

- **4 furos Ø4,09 mm** (inserts M3 heat-set Ø4,1×4,1 da BOM) em
  **(±4,24, ±4,24) mm** — quadrado de **8,49 mm**, PCD Ø12,0 mm.
- Furo central Ø6,49 mm; 2 furos Ø1,99 mm em (±7,5, 0) (parafusos do horn),
  com counterbore Ø4,49 mm na face externa.
- É esse padrão que o chassi (`cad/chassi.scad`) usa: rebaixo Ø26 mm +
  4 furos passantes Ø3,4 mm no quadrado de 8,49 mm, parafusos M3 nos inserts.

## Do README/BOM upstream

- Perna montada: **154 g**, **208,8 mm** do eixo hip pitch à ponta;
  hip pitch→joelho **83,8 mm**, joelho→ponta **125 mm**; joelho com
  16 mm de espessura, canela coberta 10,75 mm.
- 3 servos FEETECH SCS0009 por perna, todos no quadril; joelho por
  2 cabos Dyneema Ø0,35 mm com tensionamento por catraca.
- Servos em zero = 511 ticks; curso nominal ±150° por servo; joelho
  ~260° de curso mecânico.
- Par de pernas: 6 servos, 24 peças impressas, 40 inserts M3.
- Licenças: hardware CERN-OHL-W-2.0, documentação CC BY-SA 4.0.

## Assumido (não medido — confirmar antes de imprimir/montar)

1. **Orientação da interface**: o eixo hip roll é longitudinal (x do robô)
   e o disco ICR-007 externo parafusa num bulkhead transversal do chassi.
   O upstream demonstra a perna num suporte, não num corpo; a orientação
   exata do housing ICR-014/015 em relação ao disco precisa ser conferida
   na montagem real (STEP `ICR-000-AS - Fully assembly L/R`).
2. **Offset lateral roll→hip pitch = 20 mm** (`HIP_LATERAL_OFFSET` na sim):
   estimado das dimensões do housing; afeta a IK e o torque de roll.
3. **Repartição da massa da perna** na sim: 40 g (housing roll) +
   60 g (coxa) + 54 g (canela) = 154 g. O total é do upstream; a
   repartição é estimativa.
4. **Limites de junta na sim**: roll ±0,9 rad, pitch ±1,9 rad,
   knee −0,2…2,2 rad — plausíveis a partir dos cursos citados, não
   medidos com colisão entre peças.
5. Pé como esfera r=12 mm com atrito μ=1,4 (a ponta real é a canela
   impressa; borracha na ponta é recomendada no hardware).
