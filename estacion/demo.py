#!/usr/bin/env python3
"""Demo con UN brazo y el carro quieto: la carrera completa (4 vueltas) en una sola estacion.

Cada vuelta es una carrera E1 -> E4 sobre la cuna del carro, con cubos distintos:
    E1 pone          : toma el cubo del lugar k y lo deja en la cuna
    E2 quita y pone  : devuelve ese cubo a su lugar y deja en la cuna el del lugar k+1
    E3 quita y pone  : igual, con el del lugar k+2
    E4 quita         : saca el cubo de la cuna y lo devuelve a su lugar
Cada vuelta empieza por otro cubo (BANDEJA, BANDEJA2, BANDEJA3, BANDEJA4) y al final todos quedan donde estaban.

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


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--vueltas", type=int, default=4, choices=[1, 2, 3, 4])
    ap.add_argument("--sin_cambios", action="store_true", help="solo E1 pone y E4 quita")
    ap.add_argument("--repetir", action="store_true", help="repite la carrera hasta Ctrl+C")
    ap.add_argument("--pausa", type=float, default=0.0, help="segundos quieto entre roles (antes 1.0)")
    ap.add_argument("--puerto", default="/dev/ttyUSB0")
    ap.add_argument("--vel", type=int, default=100)
    ap.add_argument("--sim", action="store_true")
    ap.add_argument("--alto_bandeja", type=int, default=0, choices=[0, 1, 2])
    ap.add_argument("--alto_cuna", type=int, default=0, choices=[0, 1, 2, 3, 4])
    ap.add_argument("--t_cerrar", type=float, default=1.0)
    ap.add_argument("--abrir", type=int, default=100, help="cuanto abre la pinza (100 = todo; 50-70 = menos)")
    ap.add_argument("--t_abrir", type=float, default=0.5, help="segundos que espera con la pinza abriendose (antes 1.0)")
    ap.add_argument("--soltar_alto", type=float, default=15.0,
                    help="mm sobre el punto de agarre donde suelta el cubo en cada bandeja (antes 0)")
    ap.add_argument("--directo", action="store_true", help="sin pasar por arriba (mas rapido, puede rozar el carro)")
    a = ap.parse_args()
    a.por_arriba = not a.directo
    a.compensar, a.demo, a.alternar = False, True, False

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
            print(f"=== CARRERA {k + 1}: empieza con el cubo de {LUGARES[k]} ===", flush=True)
            t = time.time()
            d.vuelta_demo(k, cambios=not a.sin_cambios, pausa=a.pausa)
            d.ir("PASO_CUNA")
            print(f"  carrera {k + 1}: {time.time() - t:.1f} s", flush=True)
            time.sleep(a.pausa)
        print(f"DEMO TERMINADA en {time.time() - t_carrera:.1f} s: los cubos volvieron a su lugar", flush=True)
        if not a.repetir:
            break
        time.sleep(3)
    d.ir("CASA")


if __name__ == "__main__":
    main()
