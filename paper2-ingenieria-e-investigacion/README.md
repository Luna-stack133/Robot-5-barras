# Paper 2 — Supresión activa de vibraciones con una sola IMU (Ingeniería e Investigación)

**Active Vibration Suppression in a Parallel-SCARA Robot Using Single-IMU State Estimation and Pulse-Commanded Servomotors**

Datos, scripts, resultados y figuras del Paper 2. El análisis corre de principio a fin con un solo comando y
reproduce los números del manuscrito: validación del EKF, métricas en mm con video, modelo factorial, contrastes por
bloque y figuras 1–6.

*English summary: raw logs (sessions S5–S8), marker tracks, the run table (`data/runs.csv`), the exclusion log and
all analysis scripts. `python scripts/run_all.py` regenerates every number, table and figure from the raw data (~1 min).
The servo model comes from Paper 1 (`../paper1-tecnologicas/scripts/lib`).*

## Qué se probó

Un EKF de 7 estados (ángulos, velocidades, dos pares de perturbación y sesgo del giróscopo) con la BNO055 del distal
derecho, y una ley de inyección de amortiguamiento que corrige la referencia de pulsos de los servos iHSV57:
Δq = −K⁻¹·D·zona(ω̂ − q̇_ref), D = 2α√(K·M(q)), α = 0,3, zona muerta 1 °/s, recorte ±1°, lavado 1 s.

DOE: prealimentación (FF) × corrección con IMU × carga (0 / 101 g) × tarea (cuadrado 200/2000, transferencia X-Y
(0,180)↔(150,250) a 100/1000), n = 4, 64 corridas en 16 bloques aleatorizados (semilla 20261202). Estrategias:
A base, B FF, C IMU, D FF + IMU. Referencia independiente: video a 60 fps de un marcador de 20 mm.

| Resultado principal | Valor |
|---|---|
| EKF frente a video (S5, sombra) | 2,5–3,5 mm RMS (solo pulsos: 3,5–7,9 mm) |
| Latencia pulso → movimiento (LED, 240 fps) | motor 1 29,8 ms, motor 2 22,9 ms (τ identificado 25,7 ms) |
| IMU sola, cuadrado | contorno −1,59 mm (−25 %), asentamiento ±1 mm ×0,36 |
| IMU sola, transferencia | asentamiento ±1 mm ×0,57; sobrepaso +0,35 mm |
| IMU sobre FF (D frente a B), cuadrado | contorno −0,51 mm (p = 0,004), asentamiento ×0,46 |
| IMU sobre FF, transferencia | asentamiento ±0,5 mm ×2,56 (peor) |
| Interacción IMU × carga | asentamiento ×0,88 (cuadrado), ×0,67 (transferencia) |

## Estructura

```
paper2-ingenieria-e-investigacion/
├── README.md
├── requirements.txt
├── data/
│   ├── runs.csv               ← una fila por corrida analizada (80): sesión, bloque, tarea, estrategia, FF, IMU, carga, carpeta, video, sincronía
│   ├── exclusions.csv         ← exclusiones con motivo y acción
│   └── raw/
│       ├── S5/lecturas/       ← verificación: EKF en sombra, piloto de FF, golpes con rampa de α
│       ├── S6/lecturas/       ← DOE bloques 1–8
│       ├── S7/lecturas/       ← DOE bloques 9–16 (+ calibraciones de 18 puntos)
│       ├── S8/lecturas/       ← círculos A/C y latencia
│       ├── marcador/          ← posición del marcador cuadro a cuadro, un CSV por video
│       ├── orden_doe.csv · orden_s8.csv   ← orden aleatorizado de las corridas
│       └── bitacora_S5.xlsx … bitacora_S8.xlsx
├── adquisicion/firmware_1.4.1/   ← firmware de la ESP32-S3 con que se tomaron los datos (app: R5B Lab 0.4.1, en ../paper1-tecnologicas/adquisicion)
├── scripts/                   ← análisis (tabla abajo); figuras/ = Fig. 1–6
├── results/                   ← salidas numéricas y registros (results/cache/ no se versiona)
├── figures/                   ← figuras 1–6 (PNG a 300 dpi y PDF)
└── docs/
    ├── notas/                 ← plan de pruebas y revisiones de S5–S8 (registro histórico)
    └── fotos/                 ← fotografía del robot y del montaje (pendiente)
```

Cada carpeta de corrida tiene `imu.csv` (IMU, EKF y Δq a 100 Hz), `telemetria.csv` y `info.json` (configuración:
FF, corrección, α, carga). Los videos (.mp4) no están en el repositorio por su tamaño (≈ 18 GB); `data/raw/marcador/`
tiene todo lo que el análisis usa de ellos. Para rehacer el seguimiento desde los videos:
`../paper1-tecnologicas/scripts/video_tracking/ejecutar_paper2.bat`.

## Cómo correrlo

```bash
cd paper2-ingenieria-e-investigacion
python -m venv .venv
.venv\Scripts\activate          # Windows  (Linux/macOS: source .venv/bin/activate)
pip install -r requirements.txt
python scripts/run_all.py       # ~1 min. Para retomar: python scripts/run_all.py --desde 4
```

Todas las rutas son relativas a la carpeta del paper (`scripts/rutas.py`). Se verificó que la corrida completa
reproduce bit a bit las tablas y las figuras del manuscrito.

| Paso | Script | Qué hace | Salida en `results/` |
|---|---|---|---|
| 1 | `s5_ekf_video.py` | S5: error del EKF (sombra) y de los pulsos frente al video | `s5_ekf_video.json`, `.log` |
| 2 | `etapa1_sincronia_pose.py` | Rectifica cada video, sincroniza cada corrida (giro del distal en video ↔ gz) y ajusta la pose de la cámara | `sincronia.json`, `sincronia_y_pose.log` |
| 3 | `etapa2_metricas.py` | Métricas por corrida: contorno, sobrepaso, asentamiento ±1 / ±0,5 mm, error estático, RP, vibración 2–4 Hz, saturación | `metricas_corrida.csv`, `metricas.json` |
| 4 | `etapa3_estadistica.py` | Modelo factorial por tarea (sesión + FF × IMU × carga), contrastes emparejados por bloque, Holm, círculos | `resultados_estadistica.txt` |
| 5–10 | `figuras/fig1.py` … `fig6.py` | Figuras del manuscrito | `figures/` |

`orden_doe.py` y `orden_s8.py` generan el orden aleatorizado de las corridas (ya incluido en `data/raw`).

## Diccionario de `data/runs.csv`

| Columna | Significado |
|---|---|
| `sesion` | S6, S7 (DOE) o S8 (círculos) |
| `corrida`, `bloque` | Número de corrida y bloque según el orden aleatorizado |
| `tarea` | Cuadrado, Transferencia o Circulo; `circulo` = velocidad/aceleración del círculo |
| `estrategia` | A base · B FF · C IMU · D FF + IMU; `FF`, `IMU` = 0/1 |
| `carga` | `sin` (0 g) o `con` (101 g; masa real 100,75 g) |
| `run_folder` | Carpeta en `data/raw/<sesion>/lecturas/` |
| `video`, `r_sincronia_gz` | Video y correlación de la sincronía (criterio r ≥ 0,95, fijado antes del DOE) |
| `pose_rms_mm` | Residuo del ajuste de la pose de la cámara |
| `eventos_ctl_off` | Eventos de seguridad registrados (0 en todas) |

## Limitaciones declaradas

Sin ablación del acelerómetro en el robot; LQR no probado en hardware; carga de 101 g (menor que 150–250 g); la corrección
llega al recorte de ±1° el 18–30 % del tiempo en D; pose de S6 ajustada en reposos (error estático absoluto solo con S7);
registro de la IMU a ≈ 85 Hz en C y D por huecos del registro.

## Uso de IA

Claude (Anthropic) ayudó con el firmware, los scripts de análisis, las figuras y la redacción. Los autores hicieron todos
los ensayos y revisaron los resultados contra los datos crudos.
