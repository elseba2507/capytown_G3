#!/usr/bin/env python3
"""Demo con UN brazo y el carro quieto: la carrera completa (4 vueltas) en una sola estacion.

En cada vuelta k el brazo hace los cuatro roles sobre la cuna del carro:
    E1 carga     : toma el cubo de la posicion k de E1 (BANDEJA, BANDEJA2, BANDEJA3, BANDEJA4) y lo deja en la cuna
    E2 cambia    : saca el cubo de la cuna y lo vuelve a dejar (simula el intercambio)
    E3 cambia    : igual que E2
    E4 descarga  : saca el cubo de la cuna y lo devuelve a la posicion k, donde estaba
Al terminar, los 4 cubos quedan en el mismo sitio que al empezar: se puede repetir.

Usa las posiciones de este brazo (poses_extra.json) y los mismos movimientos que estacion.py. Sin MQTT.
    python3 demo.py --alto_cuna 4 --alto_bandeja 1 --t_cerrar 0.8            # 4 vueltas
    python3 demo.py --alto_cuna 4 --alto_bandeja 1 --t_cerrar 0.8 --vueltas 1
    python3 demo.py ... --sin_cambios        # solo carga y descarga (mas corto)
    python3 demo.py ... --repetir            # vuelve a empezar hasta Ctrl+C
"""
import argparse
import time

from estacion import EXTRA, POSES, BrazoSim, Estacion, ABIERTA

LUGARES = ["BANDEJA", "BANDEJA2", "BANDEJA3", "BANDEJA4"]


class Demo(Estacion):
    def __init__(self, a):                   # solo el brazo: sin broker ni solicitudes
        self.a, self.rol, self.vel = a, 1, a.vel
        if a.sim:
            self.mc = BrazoSim()
        else:
            from pymycobot.mycobot import MyCobot
            self.mc = MyCobot(a.puerto, 1000000)
            time.sleep(0.5)
        self.mc.power_on()
        time.sleep(1)
        self.delta = (0.0, 0.0)
        self.tiempos = []

    def rol_txt(self, txt):
        print(f"  {txt}", flush=True)
        self.tiempos = []


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--vueltas", type=int, default=4, choices=[1, 2, 3, 4])
    ap.add_argument("--sin_cambios", action="store_true", help="salta E2 y E3")
    ap.add_argument("--repetir", action="store_true", help="repite la carrera hasta Ctrl+C")
    ap.add_argument("--pausa", type=float, default=1.0, help="segundos quieto entre roles (para el publico)")
    ap.add_argument("--puerto", default="/dev/ttyUSB0")
    ap.add_argument("--vel", type=int, default=100)
    ap.add_argument("--sim", action="store_true")
    ap.add_argument("--alto_bandeja", type=int, default=0, choices=[0, 1, 2])
    ap.add_argument("--alto_cuna", type=int, default=0, choices=[0, 1, 2, 3, 4])
    ap.add_argument("--t_cerrar", type=float, default=1.0)
    a = ap.parse_args()
    a.compensar = False

    faltan = [n for n in LUGARES[:a.vueltas] if n not in POSES or "SOBRE_" + n not in POSES]
    if faltan:
        raise SystemExit(f"faltan posiciones en este brazo: {faltan} (ensenalas con soltar.py)")
    import json, os
    propias = json.load(open(EXTRA)) if os.path.exists(EXTRA) else {}
    if "TOMAR_CUNA" not in propias:
        print("AVISO: este brazo no tiene TOMAR_CUNA propia; usa la del codigo (de otro brazo).\n"
              "       Si no agarra el cubo de la cuna, ensenala con soltar.py: g TOMAR_CUNA y g SOBRE_CUNA", flush=True)

    d = Demo(a)
    d.ir("CASA")
    d.pinza(ABIERTA, 1.0)
    d.ir("PASO_CUNA")
    n = 0
    while True:
        n += 1
        t_carrera = time.time()
        for k in range(a.vueltas):
            lugar = LUGARES[k]
            print(f"=== VUELTA {k + 1} ({lugar}) ===", flush=True)
            t = time.time()
            d.rol_txt(f"E1 carga: toma el cubo de {lugar} y lo deja en la cuna")
            d.tomar(lugar); d.dejar("CUNA")
            time.sleep(a.pausa)
            if not a.sin_cambios:
                for e in ("E2", "E3"):
                    d.rol_txt(f"{e} cambia: saca el cubo de la cuna y deja uno en la cuna")
                    d.sacar_de_cuna(); d.dejar("CUNA")
                    time.sleep(a.pausa)
            d.rol_txt(f"E4 descarga: saca el cubo de la cuna y lo devuelve a {lugar}")
            d.sacar_de_cuna(); d.dejar(lugar)
            d.ir("PASO_CUNA")
            print(f"  vuelta {k + 1}: {time.time() - t:.1f} s", flush=True)
            time.sleep(a.pausa)
        print(f"CARRERA {n} TERMINADA en {time.time() - t_carrera:.1f} s: los cubos volvieron a su lugar", flush=True)
        if not a.repetir:
            break
        time.sleep(3)
    d.ir("CASA")


if __name__ == "__main__":
    main()
