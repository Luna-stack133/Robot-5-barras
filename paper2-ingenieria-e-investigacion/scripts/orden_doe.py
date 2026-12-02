"""Hoja de orden del DOE del Paper 2 (S6 y S7). Semilla fija: 20261202.
Un bloque = una carga + una tarea + las 4 estrategias en orden aleatorio.
Cada sesion tiene dos mitades por carga (S6 empieza sin carga, S7 con carga); dentro de cada mitad,
2 bloques de cuadrado y 2 de transferencia en orden aleatorio."""
import csv
import numpy as np
SEMILLA = 20261202
rng = np.random.default_rng(SEMILLA)
filas = []; bloque = 0; corrida = 0
for sesion, mitades in (("S6", ("sin carga", "con carga")), ("S7", ("con carga", "sin carga"))):
    for mitad, carga in enumerate(mitades, 1):
        tareas = ["Cuadrado", "Cuadrado", "Transferencia", "Transferencia"]
        rng.shuffle(tareas)
        for tarea in tareas:
            bloque += 1
            est = list(rng.permutation(list("ABCD")))
            for k, e in enumerate(est, 1):
                corrida += 1
                filas.append(dict(sesion=sesion, mitad=mitad, bloque=bloque, carga=carga, tarea=tarea,
                                  orden_en_bloque=k, estrategia=e, corrida=corrida))
with open("orden_doe.csv", "w", newline="", encoding="utf-8") as f:
    w = csv.DictWriter(f, fieldnames=list(filas[0])); w.writeheader(); w.writerows(filas)
for r in filas:
    if r["orden_en_bloque"] == 1:
        print(r["sesion"], "mitad", r["mitad"], "bloque %2d" % r["bloque"], r["carga"], r["tarea"],
              "".join(x["estrategia"] for x in filas if x["bloque"] == r["bloque"]))
