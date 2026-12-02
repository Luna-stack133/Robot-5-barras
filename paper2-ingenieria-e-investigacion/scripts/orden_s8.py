"""Orden de los circulos de la S8 (Paper 2). Semilla fija 20261203.
8 bloques de 2 corridas (A y C); 4 bloques por velocidad, agrupados por velocidad (un video por velocidad)."""
import csv
import numpy as np
rng = np.random.default_rng(20261203)
vel = ["100/1000", "200/2000"]; rng.shuffle(vel)
filas = []; k = 0
for g, v in enumerate(vel):
    for b in range(4):
        par = list(rng.permutation(["A", "C"]))
        for e in par:
            k += 1
            filas.append(dict(corrida=k, bloque=4 * g + b + 1, video=g + 1, circulo=v, estrategia=e))
with open("orden_s8.csv", "w", newline="", encoding="utf-8") as f:
    w = csv.DictWriter(f, fieldnames=list(filas[0])); w.writeheader(); w.writerows(filas)
for r in filas: print(r)
