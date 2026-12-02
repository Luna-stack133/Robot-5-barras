# Paper 2 — Revisión de la S5 (1 dic 2026)

Veredicto: **se sigue con la S6**, con cuatro condiciones (al final).

## Datos
- 27 corridas en `data/raw/S5/lecturas`, 3 videos (calibración, Sombra sin carga, Sombra con 100 g).
- Primer intento descartado: la BNO055 entregaba ceros (se reinició al encender los servos). Se resolvió con RST de la ESP32 y se repitió todo.
- Seguimiento del marcador en `data/raw/marcador/S5_<video>_marcador.csv`, con tamaño inicial del marcador fijo (sin eso el video 3 se enganchaba al contorno de la tapa azul).

## Resultados
| Verificación | Resultado |
|---|---|
| IMU | \|a\| = 9,7 m/s² en todas las corridas, sin lecturas inválidas, sin CTL_OFF |
| Marcador | 100 % de los cuadros en los 3 videos; cuadro de 20 mm tras rectificar: 0,08–0,13 mm RMS |
| Calibración (18 puntos, modelo nominal) | 1,49 mm RMS, 2,21 mm máx |
| Sincronización por rapidez con el comando | r = 0,66–0,77 (5 de 7 corridas bajo 0,75) |
| Sincronización con el giroscopio (giro del distal en el video vs gz) | r = 0,996–0,998 en las 7 corridas |
| Error EKF vs video (Sombra) | RMS 2,5–3,5 mm, p95 4,0–7,4 mm |
| Error solo pulsos vs video | RMS 3,5–7,9 mm, p95 7,0–17,5 mm |
| t_ekf | 1,27 / 1,85 ms (último / máximo) |

### Prealimentación (gz medido vs giro del distal según el plan, filtrado 100 ms)
| Condición | Retardo | Error de tasa |
|---|---|---|
| Sin prealimentación, cuadrado 200/2000 | 79–83 ms | 12,6–13,6 °/s |
| Ganancia 0,5, cuadrado 200/2000 | 31 ms | 7,0 °/s |
| Ganancia 1,0, cuadrado 200/2000 | 7 ms | 3,5 °/s |
| Sin prealimentación, transferencia | 82–85 ms | 5,6–5,9 °/s |
| Ganancia 1,0, transferencia (0 y 100 g) | 12–16 ms | 2,7–2,8 °/s |

Ganancia del DOE: **1,0**.

### Rampa de α con golpes en (0, 180)
Mediana del tiempo hasta 10 % del pico: 1040 / 915 / 710 / 670 ms para α = 0 / 0,1 / 0,2 / 0,3
(valores corregidos con la base de tiempo de la IMU; la primera revisión daba 930 / 790 / 630 / 600 ms con una base aproximada).

### Observaciones
- La corrección Activa llega al recorte de 1° el 15–31 % del tiempo en las figuras con carga.
- Parte 3 se hizo con α = 0,1 en Sombra (debía ser 0,3). No afecta la validación del EKF.
- La cámara se movió entre el video 1 y el 2; se resolvió con la pose de cada video ajustada en los reposos de la transferencia (1,4–1,6 mm RMS).

## Condiciones para S6/S7
1. No tocar el celular durante la sesión; repetir la secuencia de 18 puntos.
2. Criterio de sincronización: correlación del giro del distal (video) con gz, r ≥ 0,95. Fijado antes del DOE.
3. Revisar \|a\| ≈ 9,8 m/s² antes de cada bloque.
4. Carga: escribir 101 g en la app (masa real 100,75 g).
