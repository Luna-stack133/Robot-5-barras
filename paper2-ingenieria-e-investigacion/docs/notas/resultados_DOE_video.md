# Paper 2 — Resultados del DOE con video (S6 + S7, 64 corridas) y círculos (S8)

Análisis del 2 dic 2026. Scripts: `scripts/etapa1_sincronia_pose.py`, `etapa2_metricas.py`, `etapa3_estadistica.py`.

## Método (resumen)
- Marcador encontrado en el 100 % de los cuadros de los 18 videos. Rectificación del plano con el cuadro de 20 mm (residuo 0,06–0,11 mm; 0,28 mm en los videos 1–2 de S6, cámara más cerca).
- Sincronía de cada corrida con su video: correlación del giro del distal medido en el video con gz de la IMU, r = 0,9946–0,9990 en las 80 corridas.
- Pose de la cámara: S7 y S8 con la secuencia de 18 puntos de cada video (RMS 1,2–2,0 mm con el modelo nominal, escala 0,990–0,997). S6 transferencias: reposos en 2 puntos. S6 cuadrados: giro por la dirección de los tramos rectos y traslación por el reposo en (25, 240). El error estático absoluto solo es confiable en S7; las comparaciones dentro de cada bloque no dependen de la pose.
- Asentamiento: respecto a la posición final de la pausa, banda sostenida 0,2 s, piso de 1 cuadro (1/60 s). Ninguna corrida censurada.
- Modelo por tarea: y ~ sesión + FF × IMU × carga (codificación ±1, efecto = diferencia entre niveles), tiempos en log. Contrastes emparejados por bloque (8 bloques). Holm sobre las 4 métricas principales.

## Medias por estrategia
Cuadrado 200/2000 (0 g / 101 g):
| Métrica | A | B | C | D |
|---|---|---|---|---|
| Contorno RMS (mm) | 5,64 / 6,97 | 2,35 / 2,37 | 4,22 / 5,22 | 2,09 / 1,61 |
| Sobrepaso al parar (mm) | 5,9 / 7,3 | 2,1 / 2,4 | 7,1 / 7,2 | 1,3 / 1,2 |
| Asentamiento ±1 mm (s) | 0,83 / 1,03 | 0,25 / 0,29 | 0,33 / 0,33 | 0,13 / 0,12 |

Transferencia 100/1000 (0 g / 101 g), mediana por punto:
| Métrica | A | B | C | D |
|---|---|---|---|---|
| Sobrepaso (mm) | 3,06 / 3,04 | 0,65 / 0,93 | 3,34 / 3,46 | 1,24 / 0,80 |
| Asentamiento ±1 mm (s) | 0,43 / 0,48 | 0,01 / 0,05 | 0,24 / 0,27 | 0,03 / 0,01 |
| Asentamiento ±0,5 mm (s) | 0,61 / 0,69 | 0,06 / 0,13 | 0,36 / 0,38 | 0,24 / 0,21 |
| RP ISO 9283 (mm) | 0,29 / 0,32 | 0,39 / 0,42 | 0,36 / 0,37 | 0,50 / 0,39 |

## Contrastes emparejados por bloque (media [IC95], p)
Cuadrado:
- Contorno RMS: C−A −1,59 mm [−1,85, −1,32] p<0,001; B−A −3,94 [−4,74, −3,14]; D−B −0,51 [−0,80, −0,23] p=0,004.
- Asentamiento ±1 mm: C/A ×0,36; B/A ×0,29; D/B ×0,46 [0,36, 0,58] p<0,001.
- Sobrepaso: C−A +0,52 (ns); D−B −1,00 [−1,29, −0,70] p<0,001.
- Sensibilidad solo S7: D−B −0,39 mm (p = 0,12), C−A −1,60 (p = 0,005).

Transferencia:
- Sobrepaso: C−A +0,35 mm (p<0,001); B−A −2,26; D−B +0,23 (ns).
- Asentamiento ±1 mm: C/A ×0,57 [0,55, 0,58]; B/A ×0,06; D/B ×0,78 (ns).
- Asentamiento ±0,5 mm: C/A ×0,57; B/A ×0,13; **D/B ×2,56 [1,53, 4,26] p = 0,003**.
- Error estático: FF +0,33 mm (llega corto, sin sobrepaso); IMU sin efecto.
- RP y deriva: sin diferencias relevantes (RP 0,3–0,5 mm).

Interacción IMU × carga en asentamiento ±1 mm: cuadrado ×0,88 (p = 0,02), transferencia ×0,67 (p < 0,001): la IMU ayuda más con carga.

## Círculos (S8, A vs C, 4 bloques)
- 200/2000: contorno RMS 6,50 → 4,55 mm (C−A −1,96 [−2,88, −1,03], p = 0,007); asentamiento 1,10 → 0,46 s.
- 100/1000: 2,26 → 2,09 mm (ns); asentamiento 0,44 → 0,27 s.
