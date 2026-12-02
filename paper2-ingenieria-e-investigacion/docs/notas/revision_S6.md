# Paper 2 — Revisión de la S6 (1 dic 2026)

## Integridad
- 32/32 corridas en el orden exacto de `data/raw/orden_doe.csv` (semilla 20261202), bloques 1–8.
- Configuración correcta en todas: FF 1,0; α 0,3; zona 1 °/s; Δq máx 1°; lavado 1 s; carga 0 g (bloques 1–4) y 101 g (5–8).
- IMU \|a\| = 9,71–9,73 m/s² en todas, sin lecturas inválidas, sin CTL_OFF, sin corridas interrumpidas.
- No se hizo la secuencia de 18 puntos; 8 videos (uno por bloque). Pose de cámara: reposos de la transferencia en los videos de transferencia; dirección de los tramos y reposo en los de cuadrado. Por eso el error estático absoluto solo se reporta con S7.
- En C y D el registro de la IMU tiene huecos > 25 ms (≈ 85 Hz en vez de 100 Hz); en A y B casi ninguno. El EKF del robot corre a 100 Hz; el hueco es del registro.

## Lectura preliminar con la IMU (error de tasa, °/s)
La prealimentación domina (−50 a −70 % de error de tasa, retardo de ~80 a ~15 ms). La corrección con IMU sola mejora ~10–20 % frente a A; sumada a FF no mejora en esta métrica. Ver `resultados_DOE_video.md` para las métricas en mm.
