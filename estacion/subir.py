#!/usr/bin/env python3
"""Sube (o baja) posiciones guardadas N mm en vertical usando la cinematica del propio brazo.

    python3 subir.py 10 TOMAR_CUNA CUNA_1CM     # sube 1 cm esas posiciones y las guarda
    python3 subir.py -10 BANDEJA                 # baja 1 cm

Cerrar antes estacion.py. Guarda en poses_extra.json (lo usa estacion.py).
"""
import json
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
d = json.load(open(EXTRA)) if os.path.exists(EXTRA) else {}
for n in nombres:
    if n not in POSES:
        print(n, "no existe"); continue
    mc.send_angles(POSES[n], 30)
    time.sleep(3.5)
    c0 = mc.get_coords()
    obj = list(c0); obj[2] += mm
    mc.send_coords(obj, 20, 1)
    time.sleep(3)
    c1, a1 = mc.get_coords(), mc.get_angles()
    dz = c1[2] - c0[2]
    if abs(dz - mm) > 4 or not a1:
        print(f"{n}: el brazo no llego (se movio {dz:.0f} mm de {mm:.0f}); no se guardo")
        continue
    d[n] = [round(x, 1) for x in a1]
    POSES[n] = d[n]
    print(f"{n}: {dz:+.0f} mm -> {d[n]}")
json.dump(d, open(EXTRA, "w"), indent=1)
print("guardado en", EXTRA)
