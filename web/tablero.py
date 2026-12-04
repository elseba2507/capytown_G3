#!/usr/bin/env python3
"""Tablero de Pits (web) del equipo capytown_G3 para la carrera GranPrix. Un solo archivo.

Cubre los bloques de la seccion 8 del reto:
  Control         INICIAR (cuenta 3-2-1), E-STOP rojo siempre visible, Reset carrito, Reiniciar vuelta
  Cronometraje    cronometro, vuelta n/N, ultima, mejor y delta; tiempo por sector (E1->E2, E2->E3,
                  E3->E4, E4->E1) con colores F1: morado mejor de la tanda, verde mejor personal, amarillo
  Estaciones      estado de E1..E4 (libre, intercambiando, reintento, falla), tiempo de pit, error antes
                  y despues
  Carrito         pieza a bordo, escalas cd y ca, v, w, bateria, latencia y video (si el carro lo sirve)
  Banderas        verde en carrera, amarilla en reintento, roja en E-STOP o bandera roja, cuadros al final
  Intervenciones  contador grande y bitacora (hora, tipo, origen, detalle) tomada de los mensajes evento

Cada clic web que cuenta como intervencion (E-STOP, Reset carrito, Reiniciar vuelta) y cada intervencion
fisica que anota el equipo se publica en granprix/eqNN/evento (tipo "intervencion"); el tablero las cuenta
desde ese topico, igual que la bitacora de Race Control. Las ordenes al carro van por granprix/eqNN/comando.

Modos:
  prueba (por defecto)  el tablero hace de Race Control: INICIAR publica la fase "carrera" y el turno,
                        E-STOP quita el turno de nuestro carro.
  --oficial             Race Control manda la fase, el turno y las banderas. INICIAR solo se habilita con
                        el turno y manda la orden al carro por granprix/eqNN/comando.

Evidencia de cada corrida (desde INICIAR) en evidencia/AAAAMMDD_HHMMSS/ con los nombres de la seccion 9:
mensajes.csv, vueltas.csv, pits.csv, intervenciones.csv y sensores.csv (con lo que trae la telemetria).

    python3 tablero.py --broker 172.32.1.21 --vueltas 4            # en el lab (broker en el carro)
    python3 tablero.py --broker localhost                          # en casa, con carro_simulado.py
    python3 tablero.py --broker IP_RACE_CONTROL --oficial          # carrera oficial

Luego abrir http://localhost:8080 (o http://IP_DE_ESTA_MAQUINA:8080 desde otro equipo de la red).
"""
import argparse
import csv
import json
import math
import os
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import paho.mqtt.client as mqtt

ANTERIOR = {1: 4, 2: 1, 3: 2, 4: 3}       # estacion de la que viene el carro (sentido antihorario)
SECTOR = {2: 0, 3: 1, 4: 2, 1: 3}         # sector que termina al salir de cada estacion: S1..S4
PIEZA_SALE = {1: "A", 2: "B", 3: "C", 4: ""}


class Tablero:
    def __init__(self, a):
        self.a, self.eq = a, a.equipo
        self.base = f"granprix/eq{a.equipo:02d}"
        self.lock = threading.Lock()
        self.fase, self.bandera, self.autorizado = "?", "verde", not a.oficial
        self.estaciones = {n: {"estado": "?", "pit": None, "antes": None, "despues": None} for n in (1, 2, 3, 4)}
        self.nueva_corrida(guardar=False)
        self.listo = False
        self.cli = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=f"tablero{a.equipo:02d}")
        self.cli.on_connect = self.conectado
        self.cli.on_message = self.mensaje
        self.cli.reconnect_delay_set(1, 3)
        self.cli.connect_async(a.broker, a.puerto, keepalive=5)
        self.cli.loop_start()

    # ---------------- corrida y evidencia ----------------
    def nueva_corrida(self, guardar=True):
        self.t_largada = self.t_fin = None
        self.vueltas, self.pits, self.intervenciones = [], [], []
        self.paradas = {}                       # estacion -> parada abierta (llegada, solicitudes)
        self.salida = None                      # (estacion, hora) de la ultima salida de un pit
        self.sectores, self.ok_vuelta = [None] * 4, set()
        self.reintentos, self.t_reintento = 0, 0.0
        self.tele, self.t_tele, self.latencia = {}, 0.0, None
        self.log = deque(maxlen=14)
        self.carpeta = None
        for e in self.estaciones.values():
            e.update(pit=None, antes=None, despues=None)
        if guardar:
            self.carpeta = os.path.join("evidencia", time.strftime("%Y%m%d_%H%M%S"))
            os.makedirs(self.carpeta, exist_ok=True)

    def csv(self, nombre, fila, cabecera):
        if not self.carpeta:
            return
        ruta = os.path.join(self.carpeta, nombre)
        nuevo = not os.path.exists(ruta)
        with open(ruta, "a", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            if nuevo:
                w.writerow(cabecera)
            w.writerow(fila)

    def anotar(self, texto):
        self.log.appendleft(f"{time.strftime('%H:%M:%S')}  {texto}")

    def t_carrera(self, ahora=None):
        if self.t_largada is None:
            return 0.0
        return (self.t_fin or ahora or time.time()) - self.t_largada

    # ---------------- MQTT ----------------
    def conectado(self, cli, ud, flags, rc, props=None):
        for t in ("granprix/carrera/#", f"{self.base}/#", "granprix/estacion/+/+"):
            cli.subscribe(t, qos=1)
        if not self.a.oficial and not self.listo:      # solo la primera vez: nada arranca antes de INICIAR
            self.listo = True
            self.publicar("granprix/carrera/estado", True, tanda="capytown", fase="espera", equipos=[self.eq])
        with self.lock:
            self.anotar(f"conectado al broker {self.a.broker}")

    def mensaje(self, cli, ud, m):
        try:
            d = json.loads(m.payload)
        except ValueError:
            return
        t, ahora = m.topic, time.time()
        with self.lock:
            self.csv("mensajes.csv", [f"{ahora:.3f}", t, m.payload.decode(errors="replace")], ["t", "topico", "mensaje"])
            p = t.split("/")
            if t == "granprix/carrera/estado":
                fase = d.get("fase")
                if fase == "carrera" and self.fase != "carrera" and self.eq in d.get("equipos", []) and not self.t_largada:
                    self.t_largada, self.t_fin = ahora, None
                    self.anotar("LARGADA")
                elif fase == "fin" and self.t_largada and not self.t_fin:
                    self.t_fin = ahora
                self.fase = fase
            elif t == "granprix/carrera/bandera":
                self.bandera = d.get("bandera", "verde")
                if self.bandera == "cuadros" and self.t_largada and not self.t_fin:
                    self.t_fin = ahora
                self.anotar(f"bandera {self.bandera}")
            elif t == f"{self.base}/turno":
                self.autorizado = bool(d.get("autorizado", False))
            elif t == f"{self.base}/telemetria":
                self.telemetria(d, ahora)
            elif t == f"{self.base}/evento":
                self.evento(d, ahora)
            elif t == f"{self.base}/vuelta":
                self.cerrar_vuelta(d, ahora)
            elif len(p) == 4 and p[1] == "estacion" and p[2].isdigit() and int(p[2]) in self.estaciones:
                n = int(p[2])
                if p[3] == "estado":
                    self.estaciones[n]["estado"] = d.get("estado", "?")
                elif p[3] == "solicitud" and d.get("equipo") == self.eq:
                    self.solicitud(n, d, ahora)
                elif p[3] == "resultado" and d.get("equipo") == self.eq and n in self.paradas:
                    self.resultado(n, d, ahora)

    def telemetria(self, d, ahora):
        self.tele, self.t_tele = d, ahora
        if d.get("ts"):
            self.latencia = max(0.0, ahora - d["ts"]) * 1000      # ms (relojes sincronizados por NTP)
        pose = d.get("pose") or {}
        self.csv("sensores.csv", [f"{ahora:.3f}", pose.get("x"), pose.get("y"), pose.get("th"), d.get("velocidad"),
                                  d.get("w"), d.get("ax"), d.get("ay"), d.get("gz"), d.get("bateria")],
                 ["t", "x", "y", "theta_deg", "v", "w", "ax", "ay", "giro_z", "bateria"])

    def evento(self, d, ahora):
        tipo = d.get("tipo")
        if tipo == "reintento":
            self.reintentos += 1
            self.t_reintento = ahora
        if tipo == "intervencion":
            i = {"t": round(self.t_carrera(ahora), 1), "hora": time.strftime("%H:%M:%S"),
                 "vuelta": len(self.vueltas) + 1, "tipo": d.get("clase", "fisica"),
                 "origen": d.get("origen", "web"), "detalle": d.get("detalle", "")}
            self.intervenciones.append(i)
            self.csv("intervenciones.csv", [f"{i['t']:.1f}", i["tipo"], i["origen"], i["detalle"]],
                     ["tiempo_s", "tipo", "origen", "descripcion"])
            self.anotar(f"INTERVENCION ({i['tipo']}, {i['origen']}): {i['detalle']}")
        else:
            self.anotar(f"evento {tipo} en E{d.get('estacion')}")

    def solicitud(self, n, d, ahora):
        for otra in [k for k in self.paradas if k != n]:          # el carro ya se fue de esa estacion
            self.cerrar_parada(otra, ahora, False, "sin respuesta")
        pose = d.get("pose", {})
        err = math.hypot(pose.get("dx", 0), pose.get("dy", 0)) * 100
        par = self.paradas.setdefault(n, {"llegada": ahora, "sol": [], "vuelta": len(self.vueltas) + 1})
        par["sol"].append((round(err, 1), round(abs(pose.get("dth", 0)), 1)))
        if len(par["sol"]) == 1:
            self.estaciones[n]["antes"] = par["sol"][0]
            self.estaciones[n]["despues"] = None
        self.anotar(f"E{n} solicitud: error {err:.1f} cm, {pose.get('dth', 0):+.1f}°")

    def resultado(self, n, d, ahora):
        if d.get("ok"):
            self.cerrar_parada(n, ahora, True, "")
            if self.salida and self.salida[0] == ANTERIOR[n]:
                self.sectores[SECTOR[n]] = round(ahora - self.salida[1], 1)
            self.salida = (n, ahora)
            self.ok_vuelta.add(n)
        else:
            self.anotar(f"E{n} RECHAZO ({d.get('motivo', 'fuera de tolerancia')})")

    def cerrar_parada(self, n, ahora, ok, motivo):
        par = self.paradas.pop(n)
        t_pit = ahora - par["llegada"]
        antes, despues = par["sol"][0], par["sol"][-1]
        reint = len(par["sol"]) - 1
        pit = {"vuelta": par["vuelta"], "est": n, "t": round(t_pit, 1), "ok": ok, "antes": antes,
               "despues": despues, "reint": reint}
        self.pits.append(pit)
        e = self.estaciones[n]
        e["despues"] = despues
        if ok:
            e["pit"] = round(t_pit, 1)
        self.csv("pits.csv", [par["vuelta"], n, f"{par['llegada']:.3f}", f"{t_pit:.1f}", antes[0], antes[1],
                              despues[0], despues[1], reint, self.tele.get("cd"), self.tele.get("ca"),
                              PIEZA_SALE[n] if ok else "", int(ok), motivo],
                 ["vuelta", "estacion", "llegada", "t_pit_s", "err_antes_cm", "ang_antes_deg", "err_despues_cm",
                  "ang_despues_deg", "reintentos", "cd", "ca", "pieza", "ok", "motivo"])
        self.anotar(f"E{n} {'OK' if ok else 'SIN CAMBIO'} · pit {t_pit:.1f} s · {antes[0]} → {despues[0]} cm")

    def cerrar_vuelta(self, d, ahora):
        n = d.get("numero", len(self.vueltas) + 1)
        ini, fin = d.get("t_inicio", ahora), d.get("t_fin", ahora)
        valida = {1, 2, 3, 4} <= self.ok_vuelta
        ints = sum(1 for i in self.intervenciones if i["vuelta"] == n)
        v = {"n": n, "t": round(fin - ini, 1), "sect": self.sectores, "valida": valida, "ints": ints}
        self.vueltas.append(v)
        self.csv("vueltas.csv", [n, f"{ini:.3f}", f"{fin:.3f}", f"{fin - ini:.1f}"] + self.sectores + [ints, int(valida)],
                 ["vuelta", "inicio", "fin", "tiempo_s", "s1", "s2", "s3", "s4", "intervenciones", "valida"])
        self.anotar(f"VUELTA {n}: {fin - ini:.1f} s {'válida' if valida else 'NO válida'}")
        # el pit de E1 que cierra esta vuelta es tambien la carga de la siguiente
        self.sectores, self.ok_vuelta = [None] * 4, ({1} if 1 in self.ok_vuelta and self.salida and self.salida[0] == 1 else set())
        if len(self.vueltas) >= self.a.vueltas and not self.t_fin:
            self.t_fin = ahora

    def publicar(self, topico, retener=False, **campos):
        self.cli.publish(topico, json.dumps({"v": 1, "ts": time.time(), "equipo": self.eq, **campos}),
                         qos=1, retain=retener)

    def intervencion(self, clase, origen, detalle):
        self.publicar(f"{self.base}/evento", tipo="intervencion", clase=clase, origen=origen, detalle=detalle)

    # ---------------- botones ----------------
    def accion(self, nombre, datos):
        prueba = not self.a.oficial
        if nombre == "iniciar":
            if not prueba and not self.autorizado:
                return "sin turno: Race Control todavia no nos dio la pista"
            with self.lock:
                self.nueva_corrida()
                self.fase = "?"
                if not prueba:
                    self.t_largada = time.time()
                self.anotar(f"INICIAR · evidencia en {self.carpeta}")
            self.publicar(f"{self.base}/comando", accion="iniciar")
            if prueba:
                self.publicar(f"{self.base}/turno", True, autorizado=True, tanda="capytown")
                self.publicar("granprix/carrera/bandera", bandera="verde")
                self.publicar("granprix/carrera/estado", True, tanda="capytown", fase="carrera", equipos=[self.eq])
        elif nombre == "estop":
            self.publicar(f"{self.base}/comando", accion="estop")
            if prueba:
                self.publicar(f"{self.base}/turno", True, autorizado=False, tanda="capytown")
            else:
                with self.lock:
                    self.autorizado = False
            self.intervencion("web", "web", "E-STOP")
        elif nombre == "reanudar":
            self.publicar(f"{self.base}/comando", accion="reanudar")
            if prueba:
                self.publicar(f"{self.base}/turno", True, autorizado=True, tanda="capytown")
            else:
                with self.lock:
                    self.autorizado = True
            with self.lock:
                self.anotar("reanudado")
        elif nombre in ("reset", "reiniciar_vuelta"):
            self.publicar(f"{self.base}/comando", accion=nombre)
            self.intervencion("web", "web", "Reset carrito" if nombre == "reset" else "Reiniciar vuelta")
        elif nombre == "fin":
            self.publicar(f"{self.base}/comando", accion="fin")
            if prueba:
                self.publicar("granprix/carrera/bandera", bandera="cuadros")
                self.publicar("granprix/carrera/estado", True, tanda="capytown", fase="fin", equipos=[self.eq])
        elif nombre == "intervencion":
            clase = datos.get("tipo") if datos.get("tipo") in ("fisica", "teleoperacion", "software") else "fisica"
            self.intervencion(clase, "equipo", (datos.get("motivo") or "sin detalle").strip()[:120])
        return "ok"

    def estado(self):
        with self.lock:
            ahora = time.time()
            corriendo = self.t_largada is not None and self.t_fin is None
            if self.t_fin:
                bandera = "cuadros"
            elif self.bandera == "roja" or not self.autorizado:
                bandera = "roja"
            elif corriendo and (ahora - self.t_reintento < 6 or any(len(p["sol"]) > 1 for p in self.paradas.values())):
                bandera = "amarilla"
            elif corriendo:
                bandera = "verde"
            else:
                bandera = "espera"
            est = {}
            for n, e in self.estaciones.items():
                par = self.paradas.get(n)
                fase = e["estado"]
                if par:
                    fase = "reintento" if len(par["sol"]) > 1 and ahora - self.t_reintento < 20 else "intercambiando"
                est[n] = {**e, "fase": fase}
            return {
                "equipo": self.eq, "broker": self.a.broker, "oficial": self.a.oficial,
                "conectado": self.cli.is_connected(), "carro_vivo": ahora - self.t_tele < 2.0,
                "fase": self.fase, "bandera": bandera, "autorizado": self.autorizado,
                "t": round(self.t_carrera(ahora), 1), "corriendo": corriendo,
                "vuelta": min(len(self.vueltas) + 1, self.a.vueltas), "vueltas_meta": self.a.vueltas,
                "vueltas": self.vueltas, "sect_actual": self.sectores, "pits": self.pits[-10:],
                "reintentos": self.reintentos, "intervenciones": self.intervenciones,
                "tele": self.tele, "latencia": self.latencia, "estaciones": est,
                "en_pit": list(self.paradas), "log": list(self.log), "carpeta": self.carpeta,
                "video": self.a.video,
            }


def servidor(tab, puerto):
    class Manejador(BaseHTTPRequestHandler):
        def responder(self, cuerpo, tipo="application/json"):
            datos = cuerpo.encode()
            self.send_response(200)
            self.send_header("Content-Type", tipo + "; charset=utf-8")
            self.send_header("Content-Length", str(len(datos)))
            self.end_headers()
            self.wfile.write(datos)

        def do_GET(self):
            if self.path == "/estado":
                self.responder(json.dumps(tab.estado()))
            else:
                self.responder(PAGINA, "text/html")

        def do_POST(self):
            largo = int(self.headers.get("Content-Length", 0) or 0)
            try:
                datos = json.loads(self.rfile.read(largo) or b"{}")
            except ValueError:
                datos = {}
            self.responder(json.dumps({"r": tab.accion(self.path.strip("/"), datos)}))

        def log_message(self, *args):          # sin una linea por cada consulta
            pass

    ThreadingHTTPServer(("0.0.0.0", puerto), Manejador).serve_forever()


PAGINA = r"""<!DOCTYPE html>
<html lang="es"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>capytown_G3 · Tablero de Pits</title>
<link href="https://fonts.googleapis.com/css2?family=Archivo:wght@400;700;800;900&family=Archivo+Narrow:wght@500;700&display=swap" rel="stylesheet">
<style>
:root{--navy:#0b1d3a;--panel:#12284f;--linea:#234071;--suave:#a9b8d6;--amarillo:#ffd23f;--verde:#3fd17a;--rojo:#d62839;--morado:#9b5cff}
*{box-sizing:border-box}body{margin:0;background:var(--navy);color:#fff;font-family:Archivo,"Arial Narrow",system-ui,sans-serif}
.n{font-family:"Archivo Narrow","Arial Narrow",system-ui,sans-serif;text-transform:uppercase;letter-spacing:.04em}
.wrap{max-width:1500px;margin:0 auto;padding:16px 20px;display:flex;flex-direction:column;gap:14px}
.bug{display:flex;flex-wrap:wrap;align-items:stretch}
.bug>div{padding:8px 16px;display:flex;flex-direction:column;justify-content:center;background:var(--panel)}
.bug>div+div{border-left:1px solid var(--linea)}.bug .k{font-size:12px;color:var(--suave)}.bug .v{font-weight:900;font-size:22px;font-variant-numeric:tabular-nums}
.pill{font-size:13px;padding:6px 10px;font-weight:700}
.fila{display:flex;flex-wrap:wrap;gap:14px}
.mapa{flex:999 1 560px;min-width:0;background:var(--panel);padding:14px}
aside{flex:1 1 330px;max-width:420px;display:flex;flex-direction:column;gap:14px}
.caja{background:var(--panel);padding:16px}.tit{font-size:13px;color:var(--suave);font-weight:700;margin-bottom:8px}
button{font-family:inherit;font-weight:900;text-transform:uppercase;letter-spacing:.03em;border:0;cursor:pointer;min-height:48px;
clip-path:polygon(10px 0,100% 0,calc(100% - 10px) 100%,0 100%);font-size:14px}
button:disabled{opacity:.35;cursor:not-allowed}
.kv{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:8px 14px}
.kv div{display:flex;justify-content:space-between;align-items:baseline;gap:6px;border-bottom:1px solid var(--linea);padding:4px 0;white-space:nowrap}
.kv span:first-child{color:var(--suave)}.kv b{font-variant-numeric:tabular-nums}
table{width:100%;border-collapse:collapse;font-variant-numeric:tabular-nums}
th{font-family:"Archivo Narrow",sans-serif;text-transform:uppercase;font-size:12px;color:var(--suave);text-align:right;padding:6px 8px;font-weight:700}
td{padding:7px 8px;text-align:right;border-top:1px solid var(--linea);font-weight:700}
th:first-child,td:first-child{text-align:left}
.s-best{background:var(--morado);color:#fff}.s-pb{background:var(--verde);color:var(--navy)}.s-slow{background:var(--amarillo);color:var(--navy)}
.ticker{display:flex;background:#000;overflow:hidden}.ticker span{flex:none}
#cuenta{position:fixed;inset:0;background:rgba(11,29,58,.92);display:none;align-items:center;justify-content:center;color:var(--amarillo);font-size:200px;font-weight:900;z-index:9}
#modal{position:fixed;inset:0;background:rgba(11,29,58,.85);display:none;align-items:center;justify-content:center;z-index:8}
#modal .caja{width:min(460px,92vw);display:flex;flex-direction:column;gap:12px}
#modal input{font:inherit;font-size:16px;padding:12px;border:1px solid var(--linea);background:var(--navy);color:#fff}
.tipos{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:8px}.tipos button{background:var(--linea);color:#fff}.tipos button.sel{background:var(--amarillo);color:var(--navy)}
svg text{font-family:Archivo,"Arial Narrow",system-ui,sans-serif}
@media (max-width:900px){aside{max-width:none}}
</style></head><body>
<div class="wrap">
 <div class="bug">
  <div style="background:var(--amarillo);color:var(--navy);font-weight:900;font-size:22px" id="eq">EQ 08</div>
  <div style="background:#000;font-weight:800;font-size:40px;font-variant-numeric:tabular-nums" id="reloj">00:00.0</div>
  <div><span class="k n">Vuelta</span><span class="v" id="vuelta">–</span></div>
  <div><span class="k n">Última</span><span class="v" id="ultima">–</span></div>
  <div><span class="k n">Mejor</span><span class="v" id="mejor">–</span></div>
  <div><span class="k n">Delta</span><span class="v" id="delta">–</span></div>
  <div><span class="k n">Intervenciones</span><span class="v" style="font-size:34px" id="nint">0</span></div>
  <div id="bandera" style="min-width:170px;align-items:center"><span class="k n" style="color:inherit">Bandera</span><span class="v" id="bandera-t">–</span></div>
  <div style="margin-left:auto;background:none;flex-direction:row;align-items:center;gap:8px;padding:0 4px">
   <span class="pill n" id="p-broker">broker</span><span class="pill n" id="p-carro">carro</span>
  </div>
 </div>
 <div class="fila">
  <section class="mapa"><svg id="mapa" viewBox="0 0 900 670" style="width:100%;display:block" role="img" aria-label="Pista con el carro y las 4 estaciones"></svg>
   <div style="display:flex;margin-top:8px;flex-wrap:wrap">
    <span class="n" style="background:var(--amarillo);color:var(--navy);font-weight:700;padding:6px 12px;font-size:14px">Telemetría</span>
    <span class="n" style="background:#000;padding:6px 12px;font-size:14px;font-variant-numeric:tabular-nums" id="pose">sin datos</span>
    <span class="n" style="background:var(--linea);padding:6px 12px;font-size:14px" id="estado">–</span></div>
  </section>
  <aside>
   <div class="caja" style="display:flex;flex-direction:column;gap:10px">
    <div class="tit n">Control</div>
    <button style="background:var(--verde);color:var(--navy);font-size:20px" id="b-iniciar" onclick="iniciar()">Iniciar · 3-2-1</button>
    <button style="background:var(--rojo);color:#fff;font-size:26px;min-height:66px" id="b-estop" onclick="estop()">E-STOP</button>
    <div style="display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:10px">
     <button style="background:var(--linea);color:#fff" onclick="if(confirm('Reset del carrito: cuenta como intervención. ¿Seguir?'))enviar('reset')">Reset carrito</button>
     <button style="background:var(--linea);color:#fff" onclick="if(confirm('Reiniciar la vuelta: cuenta como intervención. ¿Seguir?'))enviar('reiniciar_vuelta')">Reiniciar vuelta</button>
     <button style="background:var(--amarillo);color:var(--navy)" onclick="abrirModal()">+1 Intervención</button>
     <button style="background:#fff;color:var(--navy)" id="b-fin" onclick="if(confirm('¿Terminar la carrera (bandera a cuadros)?'))enviar('fin')">Bandera a cuadros</button>
    </div>
   </div>
   <div class="caja"><div class="tit n">Carrito</div>
    <div class="kv">
     <div><span>Pieza a bordo</span><b id="c-pieza">–</b></div><div><span>v</span><b id="c-v">–</b></div>
     <div><span>Estado</span><b id="c-estado" style="font-size:13px">–</b></div><div><span>ω</span><b id="c-w">–</b></div>
     <div><span>Escala cd</span><b id="c-cd">–</b></div><div><span>Escala ca</span><b id="c-ca">–</b></div>
     <div><span>Batería</span><b id="c-bat">–</b></div><div><span>Latencia</span><b id="c-lat">–</b></div>
    </div>
    <div id="video" style="margin-top:12px;background:#000;aspect-ratio:4/3;display:flex;align-items:center;justify-content:center;color:var(--suave)" class="n">Video en vivo del carrito</div>
   </div>
  </aside>
 </div>
 <div class="fila">
  <div class="caja" style="flex:2 1 520px;overflow-x:auto"><div class="tit n">Cronometraje · tiempo por sector (s)</div>
   <table><thead><tr><th>Vuelta</th><th>S1 E1→E2</th><th>S2 E2→E3</th><th>S3 E3→E4</th><th>S4 E4→E1</th><th>Total</th><th>Interv.</th><th>Válida</th></tr></thead><tbody id="sectores"></tbody></table>
   <div class="n" style="display:flex;gap:14px;flex-wrap:wrap;margin-top:10px;font-size:12px;color:var(--suave)">
    <span><span class="s-best" style="padding:1px 8px">&nbsp;</span> mejor de la tanda</span><span><span class="s-pb" style="padding:1px 8px">&nbsp;</span> mejor personal</span><span><span class="s-slow" style="padding:1px 8px">&nbsp;</span> más lento</span></div>
  </div>
  <div class="caja" style="flex:1 1 360px;overflow-x:auto"><div class="tit n">Pits · error antes → después</div>
   <table><thead><tr><th>V</th><th>Est.</th><th>Pit</th><th>Error (cm)</th><th>Reint.</th><th></th></tr></thead><tbody id="pits"></tbody></table></div>
  <div class="caja" style="flex:1 1 360px"><div class="tit n">Bitácora de intervenciones</div><div id="ints" style="font-size:14px"></div></div>
 </div>
 <div class="ticker"><span class="n" style="background:var(--amarillo);color:var(--navy);font-weight:700;padding:10px 14px;font-size:14px">Última hora</span>
  <div class="n" id="log" style="padding:10px 16px;font-size:15px;white-space:nowrap;overflow:hidden;color:#dbe4f5"></div></div>
 <div class="n" id="carpeta" style="font-size:12px;color:var(--suave)"></div>
</div>
<div id="cuenta"></div>
<div id="modal"><div class="caja">
 <div class="tit n" style="font-size:16px;color:#fff">Anotar intervención</div>
 <div class="tipos"><button id="t-fisica" class="sel" onclick="tipo('fisica')">Física</button><button id="t-teleoperacion" onclick="tipo('teleoperacion')">Teleoperación</button><button id="t-software" onclick="tipo('software')">Software</button></div>
 <label class="n" for="motivo" style="font-size:13px;color:var(--suave)">Qué pasó</label>
 <input id="motivo" placeholder="ej.: acomodé el carro en E3">
 <div style="display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:10px">
  <button style="background:var(--linea);color:#fff" onclick="cerrarModal()">Cancelar</button>
  <button style="background:var(--amarillo);color:var(--navy)" onclick="guardarInt()">Guardar</button></div>
</div></div>
<script>
const $=id=>document.getElementById(id);
const X0=250,Y0=530,S=200;                       // E1 = (0,0) m -> (250,530) px; 1 m = 200 px
const px=(x,y)=>[X0+x*S,Y0-y*S];
const PIEZA={A:'#ff5a4a',B:'#3fd17a',C:'#4c8dff'};  // A rojo, B verde, C azul (como en el reto)
const EST={1:{p:[0,0],dir:[0,-1],rol:'Carga',de:'',a:'A',c:[10,565]},
           2:{p:[2,0],dir:[1,0],rol:'Cambia',de:'A',a:'B',c:[670,565]},
           3:{p:[2,2],dir:[0,1],rol:'Cambia',de:'B',a:'C',c:[670,0]},
           4:{p:[0,2],dir:[-1,0],rol:'Descarga',de:'C',a:'',c:[10,0]}};
const BANDERA={verde:['#1f9d55','#fff','VERDE'],amarilla:['#ffd23f','#0b1d3a','AMARILLA'],roja:['#d62839','#fff','ROJA'],
 cuadros:['repeating-conic-gradient(#000 0 25%,#fff 0 50%) 0 0/22px 22px','#0b1d3a','A CUADROS'],espera:['#234071','#fff','ESPERA']};
let rastro=[],ult={},tipoSel='fisica',videoPuesto=false;
const esc=s=>String(s).replace(/[&<>]/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;'}[c]));
function reloj(s){if(s==null)return '–';const m=Math.floor(s/60),r=(s-m*60).toFixed(1);return String(m).padStart(2,'0')+':'+r.padStart(4,'0')}
async function enviar(a,d){const r=await (await fetch('/'+a,{method:'POST',body:JSON.stringify(d||{})})).json();if(r.r!='ok')alert(r.r);actualizar()}
function estop(){enviar(ult.autorizado===false?'reanudar':'estop')}
function iniciar(){rastro=[];const c=$('cuenta');let n=3;c.style.display='flex';c.textContent=n;
 const it=setInterval(()=>{n--;if(n>0)c.textContent=n;else if(n==0){c.textContent='¡YA!';enviar('iniciar')}else{clearInterval(it);c.style.display='none'}},1000)}
function abrirModal(){$('modal').style.display='flex';$('motivo').value='';$('motivo').focus()}
function cerrarModal(){$('modal').style.display='none'}
function tipo(t){tipoSel=t;['fisica','teleoperacion','software'].forEach(k=>$('t-'+k).className=k==t?'sel':'')}
function guardarInt(){enviar('intervencion',{tipo:tipoSel,motivo:$('motivo').value});cerrarModal()}
function cubo(x,y,l,t){return l?`<rect x="${x-t/2}" y="${y-t/2}" width="${t}" height="${t}" fill="${PIEZA[l]}" stroke="#0b1d3a" stroke-width="2"/>`+
 `<text x="${x}" y="${y+t*.32}" font-size="${t*.8}" font-weight="900" fill="#0b1d3a" text-anchor="middle">${l}</text>`:''}
function estacion(n,e){
 const s=EST[n],[cx,cy]=px(...s.p),d=s.dir;
 const bx=cx+(d[0]===0?(d[1]>0?58:-58):0), by=cy+(d[1]===0?(d[0]>0?58:-58):0);   // brazo a la derecha del carro, a 29 cm
 const tx=cx+d[0]*60, ty=cy-d[1]*60;                                              // tag delante, ~30 cm
 const f=(e&&e.fase)||'?', pit=f=='intercambiando'||f=='reintento';
 const off=f=='OFFLINE'||f=='?', falla=f=='falla';
 const col=f=='reintento'?'#ffd23f':pit?'#ffd23f':falla?'#d62839':off?'#5d6f93':'#3fd17a';
 const txt=f=='?'?'SIN SEÑAL':f.toUpperCase();
 let g='';
 if(pit)g+=`<circle cx="${cx}" cy="${cy}" r="40" fill="none" stroke="#ffd23f" stroke-width="4" opacity=".7"><animate attributeName="r" values="30;46;30" dur="1.2s" repeatCount="indefinite"/></circle>`;
 g+=`<rect x="${cx-26}" y="${cy-26}" width="52" height="52" fill="#0b1d3a" stroke="${col}" stroke-width="3" stroke-dasharray="7 5"/>`;
 g+=`<path d="M${cx-10} ${cy-12} V${cy+12} H${cx+10}" stroke="#000" stroke-width="7" fill="none"/>`;
 g+=`<line x1="${bx}" y1="${by}" x2="${(bx+cx)/2}" y2="${(by+cy)/2}" stroke="#dbe4f5" stroke-width="6" stroke-linecap="round"/>`;
 g+=`<circle cx="${bx}" cy="${by}" r="13" fill="#dbe4f5" stroke="#0b1d3a" stroke-width="3"/><circle cx="${bx}" cy="${by}" r="4" fill="#0b1d3a"/>`;
 g+=`<rect x="${tx-11}" y="${ty-11}" width="22" height="22" fill="#fff"/><rect x="${tx-6}" y="${ty-6}" width="7" height="7" fill="#000"/><rect x="${tx+1}" y="${ty-1}" width="5" height="7" fill="#000"/>`;
 const [kx,ky]=s.c, er=v=>v?v[0].toFixed(1)+' cm':'–';
 g+=`<rect x="${kx}" y="${ky}" width="220" height="100" fill="#0b1d3a"/><rect x="${kx}" y="${ky}" width="8" height="100" fill="${col}"/>`;
 g+=`<text x="${kx+20}" y="${ky+28}" font-size="26" font-weight="900" fill="#fff">E${n}</text>`;
 g+=`<text x="${kx+66}" y="${ky+26}" font-size="15" font-weight="700" fill="#a9b8d6">${s.rol.toUpperCase()}</text>`;
 const p2=kx+200; if(s.a)g+=cubo(p2,ky+20,s.a,20); if(s.de&&s.a)g+=`<text x="${p2-24}" y="${ky+26}" font-size="16" font-weight="900" fill="#a9b8d6">→</text>`;
 if(s.de)g+=cubo(s.a?p2-40:p2,ky+20,s.de,20);
 g+=`<text x="${kx+20}" y="${ky+52}" font-size="15" font-weight="800" fill="${col}">${txt}</text>`;
 g+=`<text x="${kx+20}" y="${ky+72}" font-size="14" fill="#dbe4f5">pit ${e&&e.pit!=null?e.pit+' s':'–'} · ID ${n}</text>`;
 g+=`<text x="${kx+20}" y="${ky+91}" font-size="14" fill="#dbe4f5">error ${er(e&&e.antes)} → ${er(e&&e.despues)}</text>`;
 return g}
function pieza(e){if(e.tele&&e.tele.pieza!=null)return e.tele.pieza;const ok=(e.pits||[]).filter(p=>p.ok);if(!ok.length)return '';return {1:'A',2:'B',3:'C',4:''}[ok[ok.length-1].est]}
function carro(e){const p=e.tele&&e.tele.pose;if(!p)return '';const [x,y]=px(p.x,p.y),th=-(p.th||0),l=pieza(e),vivo=e.carro_vivo;
 return `<g transform="translate(${x} ${y}) rotate(${th})"><circle r="40" fill="#3ad6ff" opacity="${vivo?.18:.06}"/>`+
 [[-16,-21],[16,-21],[-16,21],[16,21]].map(([a,b])=>`<rect x="${a-7}" y="${b-4}" width="14" height="8" rx="2" fill="#000"/>`).join('')+
 `<rect x="-28" y="-18" width="56" height="36" rx="8" fill="${vivo?'#fff':'#8a99b8'}" stroke="#0b1d3a" stroke-width="2"/>`+
 `<path d="M10 -12 L24 0 L10 12 Z" fill="#3ad6ff"/><rect x="-20" y="-10" width="22" height="20" rx="3" fill="#dbe4f5"/><circle cx="-9" cy="0" r="6" fill="#0b1d3a"/>`+
 `<rect x="-8" y="18" width="16" height="10" fill="#5d6f93"/>${cubo(0,32,l,16)}</g>`}
function mapa(e){
 const p=e.tele&&e.tele.pose;
 if(p&&e.corriendo){const [x,y]=px(p.x,p.y),u=rastro[rastro.length-1];if(!u||Math.hypot(u[0]-x,u[1]-y)>4){rastro.push([x,y]);if(rastro.length>500)rastro.shift()}}
 let g=`<rect x="${X0}" y="${Y0-2*S}" width="${2*S}" height="${2*S}" fill="none" stroke="#1a3566" stroke-width="56"/>`+
  `<rect x="${X0}" y="${Y0-2*S}" width="${2*S}" height="${2*S}" fill="none" stroke="#3a5a92" stroke-width="3" stroke-dasharray="14 10"/>`+
  `<text x="${X0+S}" y="${Y0-S}" font-size="16" font-weight="700" fill="#3a5a92" text-anchor="middle">2 m × 2 m · antihorario</text>`;
 if(rastro.length>1)g+=`<polyline points="${rastro.map(q=>q.join(',')).join(' ')}" fill="none" stroke="#ffd23f" stroke-width="6" stroke-linejoin="round" stroke-linecap="round"/>`;
 for(const n of [1,2,3,4])g+=estacion(n,e.estaciones[n]);
 $('mapa').innerHTML=g+carro(e)}
function sectores(e){
 const filas=e.vueltas.map(v=>({n:v.n,s:v.sect,t:v.t,ints:v.ints,valida:v.valida}));
 if(e.corriendo&&e.sect_actual.some(x=>x!=null))filas.push({n:e.vueltas.length+1,s:e.sect_actual,t:null,ints:null,valida:null,actual:true});
 const mejor=[0,1,2,3].map(k=>Math.min(...filas.map(f=>f.s[k]).filter(x=>x!=null)));
 return filas.map((f,i)=>{const celdas=f.s.map((x,k)=>{if(x==null)return '<td style="color:#5d6f93">–</td>';
   const previos=filas.slice(0,i).map(g=>g.s[k]).filter(y=>y!=null), pb=!previos.length||x<Math.min(...previos);
   const cls=x===mejor[k]?'s-best':pb?'s-pb':'s-slow';return `<td class="${cls}">${x.toFixed(1)}</td>`}).join('');
  return `<tr><td>${f.actual?'V'+f.n+' (en curso)':'V'+f.n}</td>${celdas}<td>${f.t!=null?reloj(f.t):'–'}</td><td>${f.ints!=null?f.ints:'–'}</td>`+
   `<td style="color:${f.valida?'#3fd17a':'#ff7a6b'}">${f.valida==null?'–':f.valida?'SÍ':'NO'}</td></tr>`}).join('')||'<tr><td colspan="8" style="color:#a9b8d6;text-align:left">Todavía sin sectores</td></tr>'}
const fx=(v,d,u)=>v==null||v===''?'–':Number(v).toFixed(d)+(u||'');
async function actualizar(){
 let e;try{e=await (await fetch('/estado')).json()}catch(x){$('p-broker').textContent='sin tablero';$('p-broker').style.background='#d62839';return}
 ult=e;const t=e.tele||{};
 $('eq').textContent='EQ '+String(e.equipo).padStart(2,'0');
 $('p-broker').textContent=e.conectado?'Broker ok':'Sin broker';$('p-broker').style.background=e.conectado?'#1f7a4d':'#d62839';
 $('p-carro').textContent=e.carro_vivo?'Carro en línea':'Carro sin señal';$('p-carro').style.background=e.carro_vivo?'#1f7a4d':'#d62839';
 $('reloj').textContent=reloj(e.t);$('vuelta').textContent=(e.t||e.vueltas.length)?e.vuelta+' / '+e.vueltas_meta:'–';
 const vt=e.vueltas.map(v=>v.t),u=vt.length?vt[vt.length-1]:null,m=vt.length?Math.min(...vt):null;
 $('ultima').textContent=reloj(u);$('mejor').textContent=reloj(m);
 $('delta').textContent=u==null?'–':(u-m>0?'+':'±')+(u-m).toFixed(1)+' s';$('delta').style.color=u!=null&&u-m>0?'#ffd23f':'#3fd17a';
 $('nint').textContent=e.intervenciones.length;$('nint').style.color=e.intervenciones.length?'#ffd23f':'#3fd17a';
 const b=BANDERA[e.bandera]||BANDERA.espera;$('bandera').style.background=b[0];$('bandera').style.color=b[1];$('bandera-t').textContent=b[2];
 let est;if(!e.conectado)est='Sin broker';else if(!e.autorizado)est=e.corriendo?'E-STOP':'Sin turno';else if(e.bandera=='roja')est='Bandera roja';
 else if(!e.t)est='Lista la largada';else if(!e.corriendo)est='Carrera terminada';else if(e.en_pit.length)est='En pit · E'+e.en_pit.join(', E');else est='En carrera';
 $('estado').textContent=est;
 $('b-iniciar').disabled=e.corriendo||(e.oficial&&!e.autorizado);$('b-fin').disabled=!e.corriendo;
 $('b-estop').textContent=e.autorizado||!e.corriendo?'E-STOP':'Reanudar';$('b-estop').style.background=e.autorizado||!e.corriendo?'#d62839':'#1f7a4d';
 const pz=pieza(e);$('c-pieza').innerHTML=pz?`<span style="background:${PIEZA[pz]};color:#0b1d3a;padding:0 8px">${pz}</span>`:'vacío';
 $('c-estado').textContent=t.estado||'–';$('c-v').textContent=fx(t.velocidad,2,' m/s');$('c-w').textContent=fx(t.w,2,' rad/s');
 $('c-cd').textContent=fx(t.cd,3);$('c-ca').textContent=fx(t.ca,3);$('c-bat').textContent=fx(t.bateria,1,' V');
 $('c-lat').textContent=e.latencia==null||!e.carro_vivo?'–':Math.round(e.latencia)+' ms';
 if(e.video&&!videoPuesto){$('video').innerHTML=`<img src="${esc(e.video)}" alt="Video en vivo del carrito" style="width:100%;height:100%;object-fit:cover">`;videoPuesto=true}
 $('sectores').innerHTML=sectores(e);
 $('pits').innerHTML=e.pits.slice().reverse().map(p=>`<tr><td>${p.vuelta}</td><td>E${p.est}</td><td>${p.ok?p.t.toFixed(1)+' s':'–'}</td>`+
  `<td>${p.antes[0].toFixed(1)} → ${p.despues[0].toFixed(1)}</td><td>${p.reint}</td><td style="color:${p.ok?'#3fd17a':'#ff7a6b'}">${p.ok?'OK':'SIN CAMBIO'}</td></tr>`).join('')||'<tr><td colspan="6" style="color:#a9b8d6">Todavía sin pits</td></tr>';
 $('ints').innerHTML=e.intervenciones.slice().reverse().map(i=>`<div style="padding:6px 0;border-top:1px solid #234071"><b>${i.hora}</b> · ${reloj(i.t)} · V${i.vuelta}<br>`+
  `<span class="n" style="color:#ffd23f">${esc(i.tipo)} · ${esc(i.origen)}</span> · ${esc(i.detalle)}</div>`).join('')||'<span class="n" style="color:#3fd17a;font-weight:700">Ninguna</span>';
 const pp=t.pose;$('pose').textContent=pp?`x ${pp.x.toFixed(2)} · y ${pp.y.toFixed(2)} · θ ${((((pp.th||0)%360)+540)%360-180).toFixed(0)}° · ${(t.velocidad||0).toFixed(2)} m/s`:'sin datos';
 $('log').textContent=e.log.join('   ·   ');$('carpeta').textContent=e.carpeta?'Evidencia: '+e.carpeta:'';
 mapa(e)}
setInterval(actualizar,300);actualizar();
</script></body></html>"""


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--broker", default="localhost")
    ap.add_argument("--puerto", type=int, default=1883)
    ap.add_argument("--equipo", type=int, default=8)
    ap.add_argument("--vueltas", type=int, default=4, help="vueltas de la carrera (la oficial es de 4)")
    ap.add_argument("--web", type=int, default=8080, help="puerto de la pagina")
    ap.add_argument("--oficial", action="store_true", help="carrera oficial: Race Control manda fase, turno y banderas")
    ap.add_argument("--video", default="", help="direccion del video en vivo del carro (MJPEG), si lo sirve")
    a = ap.parse_args()
    tab = Tablero(a)
    print(f"Tablero en http://localhost:{a.web}  (broker {a.broker}:{a.puerto}, equipo {a.equipo}, "
          f"{'oficial' if a.oficial else 'prueba'})", flush=True)
    try:
        servidor(tab, a.web)
    except KeyboardInterrupt:
        pass
