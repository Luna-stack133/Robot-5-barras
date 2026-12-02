# Paper 2 — S8 (1 dic 2026): círculos, golpes y latencia

## Integridad
- 16 círculos (A y C) en el orden de `data/raw/orden_s8.csv` (semilla 20261203), sin eventos, \|a\| 9,70–9,71 m/s².
- 2 videos con calibración de 18 puntos. El *Ir a* fue a (75, 190) en vez de (75, 240): la primera vuelta de cada video (corridas 1 y 9, ambas A) incluye la aproximación; se recorta en el análisis.

## Latencia de extremo a extremo (LED del primer pulso → inicio del movimiento del marcador)
| Motor | Escalones | Inicio del movimiento |
|---|---|---|
| 1 | 20 | 29,8 ms (IQR 28,2–31,3) |
| 2 | 20 | 22,9 ms (IQR 21,6–26,6) |

Media ≈ 26 ms, consistente con τ = 25,7 ms del Paper 1. Resolución 4,2 ms (1/240 s). Los videos de latencia no están en el repositorio.

## Círculos (video, contorno RMS)
- 200/2000: 6,50 → 4,55 mm (C−A −1,96 [−2,88, −1,03], p = 0,007); asentamiento 1,10 → 0,46 s.
- 100/1000: 2,26 → 2,09 mm (ns).
