#!/usr/bin/env python3
"""Carrera de prueba: hace de Race Control y de las 4 estaciones, para probar el carrito sin el curso.

Corre en la laptop (o en la Raspberry) y se conecta al broker (broker_prueba.py o Mosquitto).
- Publica la tanda (retenido) con el equipo y la fase; se cambia por teclado.
- Las 4 estaciones contestan cada solicitud: si la pose esta en tolerancia (<= 4 cm y <= 6 deg)
  "cambian la pieza" en t_cambio segundos y dicen ok; si no, rechazan al instante.
- Muestra las solicitudes, eventos, vueltas y (cada 5 s) la telemetria del carrito.

    python carrera_prueba.py --host 10.42.0.1 --equipo 8
    python carrera_prueba.py --host 10.42.0.1 --sin 2      # la estacion 2 es el JetCobot real

Teclas (y Enter):  c = largada (fase carrera)   r = bandera roja   v = bandera verde
                   x = la proxima solicitud se rechaza   f = fin   q = salir
"""
import argparse
import json
import math
import threading
import time

import paho.mqtt.client as mqtt


def msg(**campos):
    return json.dumps({"v": 1, "ts": time.time(), **campos})


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="10.42.0.1")
    ap.add_argument("--puerto", type=int, default=1883)
    ap.add_argument("--equipo", type=int, default=8)
    ap.add_argument("--t_cambio", type=float, default=3.0, help="segundos que tarda el 'brazo'")
    ap.add_argument("--sin", type=int, nargs="*", default=[], help="estaciones con brazo real (no se simulan)")
    a = ap.parse_args()
    eq, estado = a.equipo, {"fase": "pendiente", "rechazar": False, "t_tele": 0.0}

    cli = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="carrera_prueba")

    def tanda(fase):
        estado["fase"] = fase
        cli.publish("granprix/carrera/estado", msg(tanda="prueba", fase=fase, equipos=[eq]), qos=1, retain=True)
        print(f"[race] fase = {fase}")

    def est_estado(n, e):
        cli.publish(f"granprix/estacion/{n}/estado", msg(estado=e), qos=1, retain=True)

    def atender(n, d):
        p = d.get("pose", {})
        err, ang = math.hypot(p.get("dx", 9), p.get("dy", 9)) * 100, abs(p.get("dth", 99))
        print(f"[est {n}] SOLICITUD equipo {d.get('equipo')}: dx {p.get('dx', 0) * 100:+.1f} cm  "
              f"dy {p.get('dy', 0) * 100:+.1f} cm  dth {p.get('dth', 0):+.1f} deg  ({err:.1f} cm)")
        if estado["rechazar"] or err > 4.0 or ang > 6.0:
            estado["rechazar"] = False
            print(f"[est {n}] RECHAZA")
            cli.publish(f"granprix/estacion/{n}/resultado", msg(equipo=d.get("equipo"), ok=False), qos=1)
            return
        est_estado(n, "CAMBIANDO")
        time.sleep(a.t_cambio)
        cli.publish(f"granprix/estacion/{n}/resultado",
                    msg(equipo=d.get("equipo"), ok=True, pieza_dejo="B", t_cambio=a.t_cambio), qos=1)
        est_estado(n, "LISTA")
        print(f"[est {n}] ok, pieza cambiada en {a.t_cambio:.1f} s")
        time.sleep(1.0)
        est_estado(n, "ESPERANDO")

    def conectado(c, ud, flags, rc, props=None):
        print(f"[race] conectado al broker {a.host}:{a.puerto}")
        c.subscribe("granprix/estacion/+/solicitud", qos=1)
        c.subscribe("granprix/estacion/+/resultado", qos=1)
        c.subscribe(f"granprix/eq{eq:02d}/#", qos=1)
        for n in (1, 2, 3, 4):
            if n not in a.sin:
                est_estado(n, "ESPERANDO")
        cli.publish(f"granprix/eq{eq:02d}/turno", msg(autorizado=True, tanda="prueba"), qos=1, retain=True)
        tanda(estado["fase"])

    def mensaje(c, ud, m):
        try:
            d = json.loads(m.payload)
        except ValueError:
            return
        t = m.topic
        if t.endswith("/solicitud") and int(t.split("/")[2]) in a.sin:
            print(f"[est {t.split('/')[2]}] (brazo real) solicitud: {d.get('pose')}")
        elif t.endswith("/resultado") and int(t.split("/")[2]) in a.sin:
            print(f"[est {t.split('/')[2]}] (brazo real) resultado: ok={d.get('ok')} t_pit={d.get('t_pit')}")
        elif t.endswith("/solicitud"):
            threading.Thread(target=atender, args=(int(t.split("/")[2]), d), daemon=True).start()
        elif t.endswith("/telemetria"):
            if time.time() - estado["t_tele"] > 5.0:
                estado["t_tele"] = time.time()
                print(f"[tele] pose {d.get('pose')}  v {d.get('velocidad')}")
        elif t.endswith("/evento"):
            print(f"[evento] {d.get('tipo')} estacion {d.get('estacion')}")
        elif t.endswith("/vuelta"):
            print(f"[VUELTA {d.get('numero')}] {d.get('t_fin', 0) - d.get('t_inicio', 0):.1f} s, "
                  f"estaciones {d.get('estaciones')}")

    cli.on_connect, cli.on_message = conectado, mensaje
    cli.connect(a.host, a.puerto, keepalive=5)
    cli.loop_start()
    print(__doc__.split("Teclas")[1].strip())
    try:
        while True:
            k = input().strip().lower()[-1:]    # la ultima letra: la telemetria puede mezclarse al escribir
            if k == "c":
                tanda("carrera")
            elif k == "r":
                cli.publish("granprix/carrera/bandera", msg(bandera="roja"), qos=1)
                print("[race] BANDERA ROJA")
            elif k == "v":
                cli.publish("granprix/carrera/bandera", msg(bandera="verde"), qos=1)
                print("[race] bandera verde")
            elif k == "x":
                estado["rechazar"] = True
                print("[race] la proxima solicitud se rechaza")
            elif k == "f":
                tanda("fin")
            elif k == "q":
                break
    except (KeyboardInterrupt, EOFError):
        pass
    tanda("pendiente")
    time.sleep(0.3)
    cli.loop_stop()


if __name__ == "__main__":
    main()
