#!/usr/bin/env python3
"""Hace de carrito: manda una solicitud de pit a la estacion y muestra la respuesta.

    python3 pedir_pit.py --rol 2                      # pose perfecta
    python3 pedir_pit.py --rol 2 --dx 0.05            # 5 cm corrido: la estacion debe rechazar
"""
import argparse
import json
import time

import paho.mqtt.client as mqtt

ap = argparse.ArgumentParser()
ap.add_argument("--rol", type=int, required=True)
ap.add_argument("--broker", default="localhost")
ap.add_argument("--equipo", type=int, default=8)
ap.add_argument("--dx", type=float, default=0.0)
ap.add_argument("--dy", type=float, default=0.0)
ap.add_argument("--dth", type=float, default=0.0)
a = ap.parse_args()
base = f"granprix/estacion/{a.rol}"
fin = {}


def mensaje(c, u, m):
    d = json.loads(m.payload)
    print(f"{m.topic.split('/')[-1]}: {d}")
    if m.topic.endswith("resultado"):
        fin["ok"] = True


cli = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="pedir_pit")
cli.on_message = mensaje
cli.connect(a.broker, 1883)
cli.subscribe(f"{base}/#", qos=1)
cli.loop_start()
time.sleep(0.5)
t0 = time.time()
cli.publish(f"{base}/solicitud", json.dumps({"v": 1, "ts": t0, "equipo": a.equipo, "id": 1, "vuelta": 1,
                                             "pose": {"dx": a.dx, "dy": a.dy, "dth": a.dth}}), qos=1)
print(f"solicitud enviada a E{a.rol}, esperando...")
while "ok" not in fin and time.time() - t0 < 30:
    time.sleep(0.1)
print(f"respuesta en {time.time() - t0:.1f} s" if fin else "sin respuesta en 30 s")
