"""Corre el análisis completo del Paper 2, de los datos crudos a las figuras.
Uso:  python scripts/run_all.py            (todo, ~10 min)
      python scripts/run_all.py --desde 3  (retomar desde un paso)"""
import os, sys, subprocess, time
AQUI = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, AQUI)
from rutas import RES
PASOS = [
    ("s5_ekf_video.py", "s5_ekf_video.log"),            # 1  S5: EKF en sombra frente al video
    ("etapa1_sincronia_pose.py", "sincronia_y_pose.log"), # 2  sincronía video-IMU y pose de la cámara (80 corridas)
    ("etapa2_metricas.py", "metricas.log"),               # 3  métricas por corrida -> metricas_corrida.csv
    ("etapa3_estadistica.py", "resultados_estadistica.txt"),  # 4  modelo factorial, contrastes por bloque, Holm
] + [("figuras/fig%d.py" % k, None) for k in range(1, 7)]   # 5-10 figuras
desde = int(sys.argv[sys.argv.index("--desde") + 1]) if "--desde" in sys.argv else 1
for k, (script, log) in enumerate(PASOS, 1):
    if k < desde: continue
    t0 = time.time(); print("[%d/%d] %s" % (k, len(PASOS), script), flush=True)
    r = subprocess.run([sys.executable, os.path.join(AQUI, script)], capture_output=True, text=True)
    if log: open(os.path.join(RES, log), "w", encoding="utf-8").write(r.stdout)
    if r.returncode != 0:
        print(r.stdout[-2000:]); print(r.stderr[-4000:]); sys.exit("Falló el paso %d (%s)" % (k, script))
    print("      %.0f s" % (time.time() - t0))
print("Listo: resultados en results/ y figuras en figures/")
