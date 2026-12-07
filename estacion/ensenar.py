#!/usr/bin/env python3
"""Enseñar una posicion nueva al brazo moviendolo articulacion por articulacion (sin notebook).

    python3 ensenar.py SOBRE_BANDEJA      # parte de una posicion conocida de estacion.py

Ordenes (escribir y Enter):
    2 -3        mueve J2 -3 grados (cualquier articulacion 1..6, grados con signo)
    a / c       abre / cierra la pinza
    v NOMBRE    va a una posicion conocida (p. ej. v BANDEJA)
    g NOMBRE    guarda los angulos actuales como NOMBRE en poses_extra.json (los usa estacion.py)
    q           salir
"""
import json
import os
import sys
import time

from pymycobot.mycobot import MyCobot

from estacion import EXTRA, POSES

mc = MyCobot("/dev/ttyUSB0", 1000000)
time.sleep(0.5)
mc.power_on()
time.sleep(1)


def angulos():
    for _ in range(10):
        a = mc.get_angles()
        if isinstance(a, list) and len(a) == 6:
            return a
        time.sleep(0.1)
    return None


actual = list(POSES[sys.argv[1]]) if len(sys.argv) > 1 else angulos()
mc.send_angles(actual, 40)
time.sleep(3)
while True:
    print("angulos:", angulos())
    orden = input("> ").split()
    if not orden:
        continue
    if orden[0] == "q":
        break
    if orden[0] in ("a", "c"):
        mc.set_gripper_value(100 if orden[0] == "a" else 10, 100)
        time.sleep(1)
    elif orden[0] == "v" and len(orden) == 2:
        actual = list(POSES[orden[1]])
        mc.send_angles(actual, 40)
        time.sleep(3)
    elif orden[0] == "g" and len(orden) == 2:
        a = angulos()
        extra = json.load(open(EXTRA)) if os.path.exists(EXTRA) else {}
        extra[orden[1]] = [round(x, 1) for x in a]
        with open(EXTRA, "w") as f:
            json.dump(extra, f, indent=1)
        print(f"guardado {orden[1]} = {extra[orden[1]]} en {EXTRA}")
    elif orden[0].isdigit() and len(orden) == 2:
        j = int(orden[0]) - 1
        actual[j] += float(orden[1])
        mc.send_angles(actual, 40)
        time.sleep(1.2)
