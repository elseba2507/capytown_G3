#!/usr/bin/env python3
"""Carro simulado: manda por MQTT lo mismo que el carrito real (ejecutor.py v3.3), sin robot ni ROS.

Sirve para probar el tablero web en casa. Respeta la largada, la bandera roja y el E-STOP (turno),
hace el pit de carga en E1 antes de salir, recorre el cuadrado E1 -> E2 -> E3 -> E4 -> E1, pide el
cambio de pieza en cada esquina (a veces llega fuera de tolerancia y reintenta, como el real) y
cierra la vuelta al terminar el pit en E1. Publica telemetria a 5 Hz.

    python3 broker_prueba.py                                   # terminal 1
    python3 carrera_prueba.py --host localhost                 # terminal 2 (simula las 4 estaciones)
    python3 carro_simulado.py --rapido 4                       # terminal 3
    python3 ../web/tablero.py                                  # terminal 4 -> http://localhost:8080
"""
import argparse
import json
import math
import random
import threading
import time

import paho.mqtt.client as mqtt

LADO = 2.0
DOCKS = [(0.0, 0.0), (LADO, 0.0), (LADO, LADO), (0.0, LADO)]     # E1..E4


class Carro:
    def __init__(self, a):
        self.a, self.eq, self.base = a, a.equipo, f"granprix/eq{a.equipo:02d}"
        self.x = self.y = self.th = self.v = self.w = 0.0
        self.cd, self.ca, self.bateria, self.pieza, self.estado = 1.005, 1.03, 8.2, "", "ESPERA"
        self.estop = False
        self.fase, self.equipos, self.bandera, self.autorizado = None, [], "verde", True
        self.resultados = {}
        self.cli = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=f"carrito{a.equipo:02d}")
        self.cli.on_connect = lambda c, u, f, rc, p=None: [c.subscribe(t, qos=1) for t in (
            "granprix/carrera/estado", "granprix/carrera/bandera", f"{self.base}/turno",
            f"{self.base}/comando", "granprix/estacion/+/resultado")]
        self.cli.on_message = self.mensaje
        self.cli.connect(a.broker, a.puerto, keepalive=5)
        self.cli.loop_start()
        threading.Thread(target=self.telemetria, daemon=True).start()

    def mensaje(self, c, u, m):
        d = json.loads(m.payload)
        if m.topic == "granprix/carrera/estado":
            self.fase, self.equipos = d.get("fase"), d.get("equipos", [])
        elif m.topic == "granprix/carrera/bandera":
            self.bandera = d.get("bandera", "verde")
        elif m.topic.endswith("/comando"):
            accion = d.get("accion")
            if accion in ("estop", "reanudar"):
                self.estop = accion == "estop"
            print(f"comando: {accion}", flush=True)
        elif m.topic.endswith("/turno"):
            self.autorizado = bool(d.get("autorizado", False))
        elif m.topic.endswith("/resultado") and d.get("equipo") == self.eq:
            self.resultados[int(m.topic.split("/")[2])] = bool(d.get("ok"))

    def pub(self, topico, qos=1, **campos):
        self.cli.publish(topico, json.dumps({"v": 1, "ts": time.time(), "equipo": self.eq, **campos}), qos=qos)

    def telemetria(self):
        while True:
            self.bateria = max(7.0, self.bateria - 0.0005)
            self.pub(f"{self.base}/telemetria", qos=0, velocidad=round(self.v, 3), w=round(self.w, 2),
                     pose={"x": round(self.x, 3), "y": round(self.y, 3), "th": round(math.degrees(self.th), 1)},
                     cd=round(self.cd, 4), ca=round(self.ca, 4), bateria=round(self.bateria, 2),
                     pieza=self.pieza, estado=self.estado, vuelta=getattr(self, "vuelta", 1))
            time.sleep(0.2)

    def puede(self):
        return (self.cli.is_connected() and self.fase == "carrera" and self.eq in self.equipos
                and self.autorizado and self.bandera != "roja" and not self.estop)

    def paso(self, dt=0.05):
        """Espera dt; si no puede moverse se queda quieto hasta que pueda. Devuelve dt simulado."""
        time.sleep(dt)
        while not self.puede():
            self.v = self.w = 0.0
            time.sleep(0.1)
        return dt * self.a.rapido

    def avanzar(self, metros):
        hecho = 0.0
        while hecho < metros:
            dt = self.paso()
            self.v, self.w, self.estado = 0.10, 0.0, "NAVEGANDO"
            d = min(self.v * dt, metros - hecho)
            hecho += d
            self.x += d * math.cos(self.th)
            self.y += d * math.sin(self.th)
        self.v = 0.0

    def girar(self, rad):
        hecho = 0.0
        while hecho < rad:
            d = min(0.30 * self.paso(), rad - hecho)    # ~0,3 rad/s como el real
            self.w, self.v, self.estado = 0.30, 0.0, "GIRANDO"
            hecho += d
            self.th += d
        self.th = round(self.th / (math.pi / 2)) * (math.pi / 2)
        self.w = 0.0

    def pit(self, n):
        """Pide el cambio de pieza; si llega fuera de tolerancia, reacomoda y vuelve a pedir (2 veces)."""
        for intento in range(3):
            malo = intento == 0 and random.random() < self.a.malas
            err = random.uniform(4.5, 7.0) if malo else abs(random.gauss(1.5, 0.8))
            ang = random.uniform(0, 2 * math.pi)
            self.resultados.pop(n, None)
            self.estado = "ESTACION"
            self.pub(f"granprix/estacion/{n}/solicitud", dock=n, vuelta=self.vuelta,
                     pose={"dx": round(err * math.cos(ang) / 100, 4), "dy": round(err * math.sin(ang) / 100, 4),
                           "dth": round(random.gauss(0, 1.5), 2)})
            print(f"E{n}: solicitud (error {err:.1f} cm)", flush=True)
            t0 = time.time()
            while n not in self.resultados and time.time() - t0 < 30:
                self.paso(0.1)
            r = self.resultados.pop(n, None)
            if r:
                self.pieza = {1: "A", 2: "B", 3: "C", 4: ""}[n]
                self.cd += random.gauss(0.002, 0.002)         # "recalibra" un poco en cada pit
                self.ca += random.gauss(-0.002, 0.002)
                self.pub(f"{self.base}/evento", tipo="pit_ok", estacion=n)
                print(f"E{n}: ok", flush=True)
                return
            if r is None:
                print(f"E{n}: sin respuesta, sigue", flush=True)
                return
            if intento < 2:
                self.pub(f"{self.base}/evento", tipo="reintento", estacion=n)
                print(f"E{n}: rechazo, reintento", flush=True)
                for _ in range(int(1.5 / 0.05 / self.a.rapido) + 1):      # retrocede y vuelve
                    self.paso()

    def correr(self):
        self.vuelta = 1
        print("esperando la largada...", flush=True)
        self.paso(0.1)
        time.sleep(2 / self.a.rapido)                       # calibracion inicial (SESGO)
        self.pit(1)                                         # pit de carga en E1 (no cuenta vuelta)
        for v in range(1, self.a.vueltas + 1):
            self.vuelta, t_ini = v, time.time()
            for n in (2, 3, 4, 1):
                self.avanzar(LADO)
                self.x, self.y = DOCKS[n - 1]
                for _ in range(int(1.0 / 0.05 / self.a.rapido) + 1):     # parada y medicion del tag
                    self.paso()
                self.pit(n)
                if n != 1 or v < self.a.vueltas:
                    self.girar(math.pi / 2)
            self.pub(f"{self.base}/vuelta", numero=v, t_inicio=t_ini, t_fin=time.time(), estaciones=[2, 3, 4, 1])
            print(f"VUELTA {v} cerrada: {time.time() - t_ini:.1f} s", flush=True)
        print("FIN", flush=True)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--broker", default="localhost")
    ap.add_argument("--puerto", type=int, default=1883)
    ap.add_argument("--equipo", type=int, default=8)
    ap.add_argument("--vueltas", type=int, default=2)
    ap.add_argument("--rapido", type=float, default=1.0, help="multiplica la velocidad (4 = 4 veces mas rapido)")
    ap.add_argument("--malas", type=float, default=0.2, help="probabilidad de llegar fuera de tolerancia")
    a = ap.parse_args()
    c = Carro(a)
    try:
        c.correr()
        time.sleep(2)
    except KeyboardInterrupt:
        pass
