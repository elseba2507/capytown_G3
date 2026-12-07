#!/usr/bin/env python3
"""Suelta el brazo para moverlo a mano, lee angulos y coordenadas y guarda posiciones.

    python3 soltar.py

Enter = leer | a/c = abrir/cerrar pinza | g NOMBRE = guardar en poses_extra.json | q = salir
"""
import json
import os
import time

from pymycobot.mycobot import MyCobot

mc = MyCobot("/dev/ttyUSB0", 1000000)
time.sleep(0.5)
input("SUJETA el brazo con la mano y presiona Enter para soltarlo...")
mc.release_all_servos()
print("Brazo suelto. Muevelo a mano.")
while True:
    o = input("Enter = leer | a/c = abrir/cerrar pinza | g NOMBRE = guardar | q = salir: ").strip()
    if o == "q":
        break
    if o == "a":
        mc.set_gripper_value(100, 100)
        continue
    if o == "c":
        mc.set_gripper_value(10, 100)
        continue
    ang = mc.get_angles()
    time.sleep(0.2)
    cor = mc.get_coords()
    print("angulos:", ang)
    print("coords:  ", cor)
    if o.startswith("g ") and ang:
        f = os.path.join(os.path.dirname(os.path.abspath(__file__)), "poses_extra.json")
        d = json.load(open(f)) if os.path.exists(f) else {}
        d[o[2:].strip()] = [round(x, 1) for x in ang]
        json.dump(d, open(f, "w"), indent=1)
        print("guardado", o[2:].strip(), "en", f)
mc.power_on()
print("Brazo bloqueado otra vez.")
