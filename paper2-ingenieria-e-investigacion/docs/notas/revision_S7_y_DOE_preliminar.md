# Paper 2 — S7 (1 dic 2026) y DOE completo, revisión preliminar con la IMU

## S7: integridad
- 32/32 corridas válidas en el orden de `orden_doe.csv` (bloques 9–16), configuración correcta (FF 1,0; α 0,3; zona 1 °/s; Δq 1°; lavado 1 s; 101 g en 9–12, 0 g en 13–16).
- \|a\| 9,70–9,72 m/s² en todas; sin CTL_OFF ni interrupciones.
- 8 calibraciones de 18 puntos (una por video).
- Corrida extra excluida: `2026-12-01_16-24-35_Figura_Cuadrado_c101g` (bloque 13, A, 101 g escritos con la pesa quitada); se repitió enseguida con 0 g (16-24-56). Ver `data/exclusions.csv`.

## DOE completo (64 corridas), métrica con la IMU
Error de tasa (°/s), media de 4 réplicas:

| Tarea, carga | A | B | C | D |
|---|---|---|---|---|
| Transferencia, 0 g | 5,45 | 2,59 | 4,39 | 2,69 |
| Transferencia, 101 g | 5,59 | 2,78 | 4,47 | 2,72 |
| Cuadrado, 0 g | 12,76 | 4,13 | 11,84 | 4,50 |
| Cuadrado, 101 g | 14,03 | 4,33 | 12,30 | 4,74 |

- D/B en el cuadrado: 1,09 (p = 0,001). **En mm con el video, D mejora a B** (contorno −0,51 mm): la tasa del distal no es el error de posición del efector. Se discute en el manuscrito.
