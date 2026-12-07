#!/usr/bin/env python3
"""Sube (o baja) posiciones guardadas N mm en vertical, sin send_coords (algunos brazos no lo obedecen).

    python3 subir.py 10 TOMAR_CUNA CUNA_1CM     # sube 1 cm esas posiciones y las guarda
    python3 subir.py -10 BANDEJA                 # baja 1 cm

Mueve J2 y J3 por angulos, mide con get_coords cuanto cambia la altura y la distancia, y corrige J4
para que la pinza no cambie de inclinacion. Cerrar antes estacion.py. Guarda en poses_extra.json.
"""
import json
import math
import os
import sys
import time

from pymycobot.mycobot import MyCobot

from estacion import EXTRA, POSES

mm, nombres = float(sys.argv[1]), sys.argv[2:]
mc = MyCobot("/dev/ttyUSB0", 1000000)
time.sleep(0.5)
mc.power_on()
time.sleep(0.5)


def ir(a):
    mc.send_angles([round(x, 2) for x in a], 40)
    time.sleep(2.5)
    for _ in range(10):
        c = mc.get_coords()
        if c and len(c) == 6:
            return math.hypot(c[0], c[1]), c[2]
        time.sleep(0.2)
    raise RuntimeError("no pude leer get_coords")


def con(a, d2, d3):                      # J2 += d2, J3 += d3 y J4 compensa para mantener la inclinacion
    b = list(a); b[1] += d2; b[2] += d3; b[3] -= d2 + d3
    return b


d = json.load(open(EXTRA)) if os.path.exists(EXTRA) else {}
for n in nombres:
    if n not in POSES:
        print(n, "no existe"); continue
    a = list(POSES[n])
    r0, z0 = ir(a)
    ra, za = ir(con(a, 2, 0))
    rb, zb = ir(con(a, 0, 2))
    J = [[(ra - r0) / 2, (rb - r0) / 2], [(za - z0) / 2, (zb - z0) / 2]]   # mm por grado
    det = J[0][0] * J[1][1] - J[0][1] * J[1][0]
    if abs(det) < 1e-6:
        print(n, ": no pude calcular (det 0)"); continue
    d2 = (J[1][1] * 0 - J[0][1] * mm) / det         # queremos dr = 0, dz = mm
    d3 = (-J[1][0] * 0 + J[0][0] * mm) / det
    nuevo = con(a, d2, d3)
    r1, z1 = ir(nuevo)
    print(f"{n}: subio {z1 - z0:+.0f} mm (se corrio {r1 - r0:+.0f} mm en distancia) -> {[round(x, 1) for x in nuevo]}")
    if abs(z1 - z0 - mm) > 4 or abs(r1 - r0) > 5:
        print("   no quedo bien; no se guardo"); continue
    d[n] = [round(x, 1) for x in nuevo]
    POSES[n] = d[n]
json.dump(d, open(EXTRA, "w"), indent=1)
print("guardado en", EXTRA)
