#!/usr/bin/env python3
"""Tablero web del equipo (capytown_G3) para la carrera GranPrix. Un solo archivo.

Se conecta al broker MQTT, escucha todo lo de la carrera y lo muestra en una pagina web:
cronometro, vuelta, mapa con el carro, estado de las 4 estaciones, tiempos de pit e intervenciones.

Botones:
  INICIAR        cuenta 3-2-1 y da la largada (fase "carrera" con nuestro equipo y turno autorizado)
  E-STOP         detiene SOLO a nuestro carro (turno autorizado = false); REANUDAR lo vuelve a soltar
  +1 INTERVENCION anota una intervencion humana con su motivo
  FIN            termina la carrera (fase "fin")

Cada corrida (desde INICIAR) guarda la evidencia en evidencia/AAAAMMDD_HHMMSS/:
mensajes.csv (todo lo que paso por MQTT), vueltas.csv, pits_estacion.csv e intervenciones.csv.

    python3 tablero.py --broker 172.32.1.21                # en el lab (broker en el carro)
    python3 tablero.py --broker localhost                  # en casa, con carro_simulado.py
    python3 tablero.py --broker 172.32.1.21 --solo_ver     # carrera oficial: Race Control da la largada

Luego abrir http://localhost:8080 en el navegador (o http://IP_DE_ESTA_MAQUINA:8080 desde otra).
"""
import argparse
import csv
import json
import os
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import paho.mqtt.client as mqtt



class Tablero:
    def __init__(self, a):
        self.a, self.eq = a, a.equipo
        self.base = f"granprix/eq{a.equipo:02d}"
        self.lock = threading.Lock()
        self.nueva_corrida(guardar=False)
        self.fase, self.bandera, self.autorizado = "?", "verde", True
        self.estaciones = {n: {"estado": "?", "ultimo": None} for n in (1, 2, 3, 4)}
        self.cli = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=f"tablero{a.equipo:02d}")
        self.cli.on_connect = self.conectado
        self.cli.on_message = self.mensaje
        self.cli.reconnect_delay_set(1, 3)
        self.cli.connect_async(a.broker, a.puerto, keepalive=5)
        self.cli.loop_start()

    # ---- corrida ----
    def nueva_corrida(self, guardar=True):
        self.t_largada = self.t_fin = None
        self.vueltas, self.pits, self.intervenciones = [], [], []
        self.reintentos, self.abiertos = 0, {}          # estacion -> hora de la solicitud
        self.pose, self.vel, self.t_tele = None, 0.0, 0.0
        self.log = deque(maxlen=14)
        self.carpeta = None
        if guardar:
            self.carpeta = os.path.join("evidencia", time.strftime("%Y%m%d_%H%M%S"))
            os.makedirs(self.carpeta, exist_ok=True)

    def csv(self, nombre, fila, cabecera):
        if not self.carpeta:
            return
        ruta = os.path.join(self.carpeta, nombre)
        nuevo = not os.path.exists(ruta)
        with open(ruta, "a", newline="") as f:
            w = csv.writer(f)
            if nuevo:
                w.writerow(cabecera)
            w.writerow(fila)

    def anotar(self, texto):
        self.log.appendleft(f"{time.strftime('%H:%M:%S')}  {texto}")

    def t_carrera(self):
        if self.t_largada is None:
            return 0.0
        return (self.t_fin or time.time()) - self.t_largada

    # ---- MQTT ----
    def conectado(self, cli, ud, flags, rc, props=None):
        for t in ("granprix/carrera/#", f"{self.base}/#", "granprix/estacion/+/+"):
            cli.subscribe(t, qos=1)
        with self.lock:
            self.anotar(f"conectado al broker {self.a.broker}")

    def mensaje(self, cli, ud, m):
        try:
            d = json.loads(m.payload)
        except ValueError:
            return
        t, ahora = m.topic, time.time()
        with self.lock:
            if not t.endswith("/telemetria"):
                self.csv("mensajes.csv", [f"{ahora:.3f}", t, m.payload.decode(errors="replace")],
                         ["t", "topico", "mensaje"])
            p = t.split("/")
            if t == "granprix/carrera/estado":
                fase = d.get("fase")
                if fase == "carrera" and self.fase != "carrera" and self.eq in d.get("equipos", []):
                    self.t_largada, self.t_fin = ahora, None
                    self.anotar("LARGADA")
                elif fase == "fin" and self.t_largada and not self.t_fin:
                    self.t_fin = ahora
                self.fase = fase
            elif t == "granprix/carrera/bandera":
                self.bandera = d.get("bandera", "verde")
                self.anotar(f"bandera {self.bandera}")
            elif t == f"{self.base}/turno":
                self.autorizado = bool(d.get("autorizado", False))
            elif t == f"{self.base}/telemetria":
                self.pose, self.vel, self.t_tele = d.get("pose"), d.get("velocidad", 0.0), ahora
            elif t == f"{self.base}/evento":
                if d.get("tipo") == "reintento":
                    self.reintentos += 1
                self.anotar(f"evento {d.get('tipo')} en E{d.get('estacion')}")
            elif t == f"{self.base}/vuelta":
                dur = d.get("t_fin", ahora) - d.get("t_inicio", ahora)
                self.vueltas.append({"n": d.get("numero"), "t": round(dur, 1)})
                self.csv("vueltas.csv", [d.get("numero"), f"{dur:.1f}", f"{self.t_carrera():.1f}"],
                         ["vuelta", "duracion_s", "t_carrera_s"])
                self.anotar(f"VUELTA {d.get('numero')}: {dur:.1f} s")
                if len(self.vueltas) >= self.a.vueltas and not self.t_fin:
                    self.t_fin = ahora
            elif len(p) == 4 and p[1] == "estacion":
                n = int(p[2])
                if n not in self.estaciones:
                    return
                if p[3] == "estado":
                    self.estaciones[n]["estado"] = d.get("estado", "?")
                elif p[3] == "solicitud" and d.get("equipo") == self.eq:
                    self.abiertos[n] = ahora
                    pose = d.get("pose", {})
                    self.anotar(f"E{n} solicitud: dx {pose.get('dx', 0) * 100:+.1f} cm, "
                                f"dy {pose.get('dy', 0) * 100:+.1f} cm, dth {pose.get('dth', 0):+.1f}°")
                elif p[3] == "resultado" and d.get("equipo") == self.eq and n in self.abiertos:
                    dur = ahora - self.abiertos.pop(n)
                    ok = bool(d.get("ok"))
                    vuelta = len(self.vueltas) + 1
                    self.pits.append({"vuelta": vuelta, "est": n, "t": round(dur, 1), "ok": ok})
                    if ok:
                        self.estaciones[n]["ultimo"] = round(dur, 1)
                    self.csv("pits_estacion.csv", [vuelta, n, f"{dur:.1f}", int(ok), d.get("motivo", "")],
                             ["vuelta", "estacion", "t_respuesta_s", "ok", "motivo"])
                    self.anotar(f"E{n} {'OK' if ok else 'RECHAZO'} en {dur:.1f} s")

    def publicar(self, topico, retener=False, **campos):
        self.cli.publish(topico, json.dumps({"v": 1, "ts": time.time(), **campos}), qos=1, retain=retener)

    # ---- botones ----
    def accion(self, nombre, datos):
        if self.a.solo_ver and nombre != "intervencion":
            return "modo solo_ver: la largada y la bandera las maneja Race Control"
        if nombre == "iniciar":
            with self.lock:
                self.nueva_corrida()
                self.fase = "?"                          # para que la largada se registre de nuevo
                self.anotar(f"nueva corrida, evidencia en {self.carpeta}")
            self.publicar(f"{self.base}/turno", True, autorizado=True, tanda="capytown")
            self.publicar("granprix/carrera/bandera", bandera="verde")
            self.publicar("granprix/carrera/estado", True, tanda="capytown", fase="carrera", equipos=[self.eq])
        elif nombre == "estop":
            self.publicar(f"{self.base}/turno", True, autorizado=False, tanda="capytown")
            with self.lock:
                self.anotar("E-STOP")
        elif nombre == "reanudar":
            self.publicar(f"{self.base}/turno", True, autorizado=True, tanda="capytown")
            with self.lock:
                self.anotar("reanudado")
        elif nombre == "fin":
            self.publicar("granprix/carrera/estado", True, tanda="capytown", fase="fin", equipos=[self.eq])
        elif nombre == "intervencion":
            motivo = (datos.get("motivo") or "sin motivo").strip()[:120]
            with self.lock:
                vuelta = len(self.vueltas) + 1
                self.intervenciones.append({"t": round(self.t_carrera(), 1), "vuelta": vuelta, "motivo": motivo})
                self.csv("intervenciones.csv", [f"{self.t_carrera():.1f}", vuelta, motivo],
                         ["t_carrera_s", "vuelta", "motivo"])
                self.anotar(f"INTERVENCION: {motivo}")
        return "ok"

    def estado(self):
        with self.lock:
            ahora = time.time()
            return {
                "equipo": self.eq, "broker": self.a.broker, "solo_ver": self.a.solo_ver,
                "conectado": self.cli.is_connected(),
                "carro_vivo": ahora - self.t_tele < 2.0,
                "fase": self.fase, "bandera": self.bandera, "autorizado": self.autorizado,
                "t": round(self.t_carrera(), 1), "corriendo": self.t_largada is not None and self.t_fin is None,
                "vuelta": min(len(self.vueltas) + 1, self.a.vueltas), "vueltas_meta": self.a.vueltas,
                "vueltas": self.vueltas, "pits": self.pits[-12:], "reintentos": self.reintentos,
                "intervenciones": self.intervenciones, "pose": self.pose, "vel": self.vel,
                "estaciones": self.estaciones, "en_pit": list(self.abiertos), "log": list(self.log),
                "carpeta": self.carpeta,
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
<title>capytown_G3 · GranPrix en vivo</title>
<link href="https://fonts.googleapis.com/css2?family=Archivo:wght@400;700;800;900&family=Archivo+Narrow:wght@500;700&display=swap" rel="stylesheet">
<style>
:root{--navy:#0b1d3a;--panel:#12284f;--linea:#234071;--suave:#a9b8d6;--amarillo:#ffd23f;--verde:#3fd17a;--rojo:#d62839;--cian:#3ad6ff}
*{box-sizing:border-box}body{margin:0;background:var(--navy);color:#fff;font-family:Archivo,"Arial Narrow",system-ui,sans-serif}
.n{font-family:"Archivo Narrow","Arial Narrow",system-ui,sans-serif;text-transform:uppercase;letter-spacing:.04em}
.wrap{max-width:1440px;margin:0 auto;padding:18px 22px;display:flex;flex-direction:column;gap:14px}
.bug{display:flex;flex-wrap:wrap;align-items:stretch}
.bug>div{padding:8px 18px;display:flex;flex-direction:column;justify-content:center;background:var(--panel)}
.bug>div+div{border-left:1px solid var(--linea)}.bug .k{font-size:12px;color:var(--suave)}.bug .v{font-weight:900;font-size:22px;font-variant-numeric:tabular-nums}
.pill{font-size:13px;padding:6px 10px;font-weight:700}
.fila{display:flex;flex-wrap:wrap;gap:14px}
.mapa{flex:999 1 560px;min-width:0;background:var(--panel);padding:14px}
aside{flex:1 1 320px;max-width:400px;display:flex;flex-direction:column;gap:14px}
.caja{background:var(--panel);padding:16px}.tit{font-size:13px;color:var(--suave);font-weight:700;margin-bottom:8px}
button{font-family:inherit;font-weight:900;text-transform:uppercase;letter-spacing:.03em;border:0;cursor:pointer;min-height:52px;
clip-path:polygon(10px 0,100% 0,calc(100% - 10px) 100%,0 100%);font-size:15px}
button:disabled{opacity:.35;cursor:not-allowed}
.pit{display:flex;align-items:center;gap:10px;padding:6px 0;border-top:1px solid var(--linea)}
.chip{width:30px;height:30px;font-weight:900;display:flex;align-items:center;justify-content:center;font-size:14px;flex:none}
.ticker{display:flex;background:#000;overflow:hidden}.ticker span{flex:none}
#cuenta{position:fixed;inset:0;background:rgba(11,29,58,.92);display:none;align-items:center;justify-content:center;
color:var(--amarillo);font-size:200px;font-weight:900;z-index:9}
svg text{font-family:Archivo,"Arial Narrow",system-ui,sans-serif}
@media (max-width:900px){aside{max-width:none}}
</style></head><body>
<div class="wrap">
 <div class="bug">
  <div style="background:var(--amarillo);color:var(--navy);font-weight:900;font-size:22px" id="eq">EQ 08</div>
  <div style="background:#000;font-weight:800;font-size:40px;font-variant-numeric:tabular-nums" id="reloj">00:00.0</div>
  <div><span class="k n">Vuelta</span><span class="v" id="vuelta">–</span></div>
  <div><span class="k n">Intervenciones</span><span class="v" id="nint">0</span></div>
  <div><span class="k n">Reintentos</span><span class="v" id="nrei">0</span></div>
  <div><span class="k n">Estado</span><span class="v" style="font-size:20px" id="estado">–</span></div>
  <div style="margin-left:auto;background:none;flex-direction:row;align-items:center;gap:8px;padding:0 4px">
   <span class="pill n" id="p-vivo">● En vivo</span><span class="pill n" id="p-broker">broker</span><span class="pill n" id="p-carro">carro</span>
  </div>
 </div>
 <div class="fila">
  <section class="mapa"><svg id="mapa" viewBox="0 0 900 640" style="width:100%;display:block" role="img" aria-label="Pista con el carro y las 4 estaciones"></svg>
   <div style="display:flex;margin-top:8px">
    <span class="n" style="background:var(--amarillo);color:var(--navy);font-weight:700;padding:6px 12px;font-size:14px">Telemetría</span>
    <span class="n" style="background:#000;padding:6px 12px;font-size:14px;font-variant-numeric:tabular-nums" id="pose">sin datos</span></div>
  </section>
  <aside>
   <div class="caja" style="display:flex;flex-direction:column;gap:10px">
    <div class="tit n">Dirección de carrera</div>
    <button style="background:var(--verde);color:var(--navy);font-size:20px" id="b-iniciar" onclick="iniciar()">Iniciar · 3-2-1</button>
    <button style="background:var(--rojo);color:#fff;font-size:24px;min-height:64px" id="b-estop" onclick="estop()">E-STOP</button>
    <div style="display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:10px">
     <button style="background:var(--amarillo);color:var(--navy)" onclick="intervencion()">+1 Intervención</button>
     <button style="background:var(--linea);color:#fff" id="b-fin" onclick="if(confirm('¿Terminar la carrera?'))enviar('fin')">Bandera a cuadros</button>
    </div>
   </div>
   <div class="caja"><div class="tit n">Pits · tiempo de la estación</div><div id="pits"></div></div>
   <div class="caja"><div class="tit n">Vueltas</div><div id="vueltas" style="display:flex;flex-wrap:wrap;gap:8px"></div>
    <div class="tit n" style="margin-top:14px">Intervenciones</div><div id="ints" style="font-size:14px;color:#dbe4f5"></div></div>
  </aside>
 </div>
 <div class="ticker"><span class="n" style="background:var(--amarillo);color:var(--navy);font-weight:700;padding:10px 14px;font-size:14px">Última hora</span>
  <div class="n" id="log" style="padding:10px 16px;font-size:15px;white-space:nowrap;overflow:hidden;color:#dbe4f5"></div></div>
 <div class="n" id="carpeta" style="font-size:12px;color:var(--suave)"></div>
</div>
<div id="cuenta"></div>
<script>
const $=id=>document.getElementById(id);
const X0=250,Y0=510,S=200;                       // E1 = (0,0) m -> (250,510) px; 1 m = 200 px
const px=(x,y)=>[X0+x*S,Y0-y*S];
const PIEZA={A:'#ff7a45',B:'#c792ff',C:'#4cc9f0'};
// cada estacion: esquina (m), hacia donde mira el carro al llegar, rol, piezas, y donde va su cartel
const EST={1:{p:[0,0],dir:[0,-1],rol:'Carga',de:'',a:'A',c:[10,545]},
           2:{p:[2,0],dir:[1,0],rol:'Cambia',de:'A',a:'B',c:[670,545]},
           3:{p:[2,2],dir:[0,1],rol:'Cambia',de:'B',a:'C',c:[670,10]},
           4:{p:[0,2],dir:[-1,0],rol:'Descarga',de:'C',a:'',c:[10,10]}};
let rastro=[];
function reloj(s){const m=Math.floor(s/60),r=(s-m*60).toFixed(1);return String(m).padStart(2,'0')+':'+r.padStart(4,'0')}
async function enviar(a,d){await fetch('/'+a,{method:'POST',body:JSON.stringify(d||{})});actualizar()}
let ult={};
function estop(){enviar(ult.autorizado===false?'reanudar':'estop')}
function iniciar(){rastro=[];const c=$('cuenta');let n=3;c.style.display='flex';c.textContent=n;
 const it=setInterval(()=>{n--;if(n>0)c.textContent=n;else if(n==0){c.textContent='¡YA!';enviar('iniciar')}else{clearInterval(it);c.style.display='none'}},1000)}
function intervencion(){const m=prompt('Motivo de la intervención (ej.: acomodé el carro en E3):');if(m!==null)enviar('intervencion',{motivo:m})}
function cubo(x,y,l,t){return l?`<rect x="${x-t/2}" y="${y-t/2}" width="${t}" height="${t}" fill="${PIEZA[l]}" stroke="#0b1d3a" stroke-width="2"/>`+
 `<text x="${x}" y="${y+t*.32}" font-size="${t*.8}" font-weight="900" fill="#0b1d3a" text-anchor="middle">${l}</text>`:''}
function estacion(n,e){
 const s=EST[n],[cx,cy]=px(...s.p),d=s.dir;
 const bx=cx+(d[0]===0?(d[1]>0?58:-58):0), by=cy+(d[1]===0?(d[0]>0?58:-58):0);   // brazo a la derecha del carro, a 29 cm
 const tx=cx+d[0]*60, ty=cy-d[1]*60;                                              // tag delante, ~30 cm
 const pit=ult.en_pit&&ult.en_pit.includes(n), st=(e&&e.estado)||'?';
 const off=st=='OFFLINE'||st=='?', falla=st=='falla';
 const col=pit?'#ffd23f':falla?'#d62839':off?'#5d6f93':'#3fd17a', txt=pit?'EN PIT':off?(st=='?'?'SIN SEÑAL':'OFFLINE'):st.toUpperCase();
 let g='';
 if(pit)g+=`<circle cx="${cx}" cy="${cy}" r="40" fill="none" stroke="#ffd23f" stroke-width="4" opacity=".7"><animate attributeName="r" values="30;46;30" dur="1.2s" repeatCount="indefinite"/></circle>`;
 g+=`<rect x="${cx-26}" y="${cy-26}" width="52" height="52" fill="#0b1d3a" stroke="${col}" stroke-width="3" stroke-dasharray="7 5"/>`;
 g+=`<path d="M${cx-10} ${cy-12} V${cy+12} H${cx+10}" stroke="#000" stroke-width="7" fill="none"/>`;            // la L negra
 g+=`<line x1="${bx}" y1="${by}" x2="${(bx+cx)/2}" y2="${(by+cy)/2}" stroke="#dbe4f5" stroke-width="6" stroke-linecap="round"/>`;
 g+=`<circle cx="${bx}" cy="${by}" r="13" fill="#dbe4f5" stroke="#0b1d3a" stroke-width="3"/><circle cx="${bx}" cy="${by}" r="4" fill="#0b1d3a"/>`;
 g+=`<rect x="${tx-11}" y="${ty-11}" width="22" height="22" fill="#fff"/><rect x="${tx-6}" y="${ty-6}" width="7" height="7" fill="#000"/><rect x="${tx+1}" y="${ty-1}" width="5" height="7" fill="#000"/>`;
 const [kx,ky]=s.c;
 g+=`<rect x="${kx}" y="${ky}" width="220" height="84" fill="#0b1d3a"/><rect x="${kx}" y="${ky}" width="8" height="84" fill="${col}"/>`;
 g+=`<text x="${kx+20}" y="${ky+30}" font-size="26" font-weight="900" fill="#fff">E${n}</text>`;
 g+=`<text x="${kx+66}" y="${ky+28}" font-size="15" font-weight="700" fill="#a9b8d6">${s.rol.toUpperCase()}</text>`;
 let px2=kx+200; if(s.a)g+=cubo(px2,ky+22,s.a,20); if(s.de&&s.a)g+=`<text x="${px2-24}" y="${ky+28}" font-size="16" font-weight="900" fill="#a9b8d6">→</text>`;
 if(s.de)g+=cubo(s.a?px2-40:px2,ky+22,s.de,20);
 g+=`<text x="${kx+20}" y="${ky+56}" font-size="15" font-weight="800" fill="${col}">${txt}</text>`;
 g+=`<text x="${kx+20}" y="${ky+76}" font-size="14" fill="#dbe4f5">${e&&e.ultimo!=null?'último pit '+e.ultimo+' s':'sin pits todavía'} · ID ${n}</text>`;
 return g}
function pieza(e){const ok=(e.pits||[]).filter(p=>p.ok);if(!ok.length)return '';return {1:'A',2:'B',3:'C',4:''}[ok[ok.length-1].est]}
function carro(e){if(!e.pose)return '';const [x,y]=px(e.pose.x,e.pose.y),th=-(e.pose.th||0),l=pieza(e);
 return `<g transform="translate(${x} ${y}) rotate(${th})">`+
 `<circle r="40" fill="#3ad6ff" opacity="${e.carro_vivo?.18:.06}"/>`+
 [[-16,-21],[16,-21],[-16,21],[16,21]].map(([a,b])=>`<rect x="${a-7}" y="${b-4}" width="14" height="8" rx="2" fill="#000"/>`).join('')+
 `<rect x="-28" y="-18" width="56" height="36" rx="8" fill="${e.carro_vivo?'#fff':'#8a99b8'}" stroke="#0b1d3a" stroke-width="2"/>`+
 `<path d="M10 -12 L24 0 L10 12 Z" fill="#3ad6ff"/><rect x="-20" y="-10" width="22" height="20" rx="3" fill="#dbe4f5"/>`+
 `<circle cx="-9" cy="0" r="6" fill="#0b1d3a"/>`+
 `<rect x="-8" y="18" width="16" height="10" fill="#5d6f93"/>${cubo(0,32,l,16)}</g>`}
function mapa(e){
 if(e.pose&&e.corriendo){const [x,y]=px(e.pose.x,e.pose.y),u=rastro[rastro.length-1];if(!u||Math.hypot(u[0]-x,u[1]-y)>4){rastro.push([x,y]);if(rastro.length>400)rastro.shift()}}
 let g=`<rect x="${X0}" y="${Y0-2*S}" width="${2*S}" height="${2*S}" fill="none" stroke="#1a3566" stroke-width="56"/>`+
  `<rect x="${X0}" y="${Y0-2*S}" width="${2*S}" height="${2*S}" fill="none" stroke="#3a5a92" stroke-width="3" stroke-dasharray="14 10"/>`+
  `<text x="${X0+S}" y="${Y0-S}" font-size="16" font-weight="700" fill="#3a5a92" text-anchor="middle">2 m × 2 m · antihorario</text>`;
 if(rastro.length>1)g+=`<polyline points="${rastro.map(p=>p.join(',')).join(' ')}" fill="none" stroke="#ffd23f" stroke-width="6" stroke-linejoin="round" stroke-linecap="round"/>`;
 for(const n of [1,2,3,4])g+=estacion(n,e.estaciones[n]);
 $('mapa').innerHTML=g+carro(e)}
async function actualizar(){
 let e;try{e=await (await fetch('/estado')).json()}catch(x){$('p-broker').textContent='sin tablero';$('p-broker').style.background='#d62839';return}
 ult=e;$('eq').textContent='EQ '+String(e.equipo).padStart(2,'0');
 $('p-broker').textContent=e.conectado?'Broker ok':'Sin broker';$('p-broker').style.background=e.conectado?'#1f7a4d':'#d62839';
 $('p-carro').textContent=e.carro_vivo?'Carro en línea':'Carro sin señal';$('p-carro').style.background=e.carro_vivo?'#1f7a4d':'#d62839';
 $('p-vivo').style.background=e.corriendo?'#d62839':'#234071';$('p-vivo').textContent=e.corriendo?'● En vivo':'Fase: '+e.fase;
 $('reloj').textContent=reloj(e.t);$('vuelta').textContent=(e.t||e.vueltas.length)?e.vuelta+' / '+e.vueltas_meta:'–';
 $('nint').textContent=e.intervenciones.length;$('nrei').textContent=e.reintentos;
 let est;if(!e.conectado)est='Sin broker';else if(!e.autorizado)est='E-STOP';else if(e.bandera=='roja')est='Bandera roja';
 else if(e.fase!='carrera'&&!e.t)est='Lista la largada';else if(!e.corriendo)est='Carrera terminada';
 else if(e.en_pit.length)est='En pit · E'+e.en_pit.join(', E');else est='En carrera';$('estado').textContent=est;
 $('b-iniciar').disabled=e.solo_ver||e.corriendo;$('b-fin').disabled=e.solo_ver||!e.corriendo;$('b-estop').disabled=e.solo_ver;
 $('b-estop').textContent=e.autorizado?'E-STOP':'Reanudar';$('b-estop').style.background=e.autorizado?'#d62839':'#1f7a4d';
 $('pits').innerHTML=e.pits.slice().reverse().map(p=>`<div class="pit"><span class="chip" style="background:${p.ok?'#3fd17a':'#d62839'};color:${p.ok?'#0b1d3a':'#fff'}">E${p.est}</span>`+
  `<span class="n" style="flex:1;font-size:15px">Vuelta ${p.vuelta} · ${p.ok?'ok':'rechazo'}</span><span style="font-weight:800;font-size:18px;font-variant-numeric:tabular-nums">${p.ok?p.t.toFixed(1)+' s':'—'}</span></div>`).join('')||'<div class="n" style="color:#a9b8d6">Todavía sin pits</div>';
 $('vueltas').innerHTML=e.vueltas.map(v=>`<span class="n" style="background:#0b1d3a;padding:6px 10px;font-weight:700">V${v.n} · ${reloj(v.t)}</span>`).join('')||'<span class="n" style="color:#a9b8d6">—</span>';
 $('ints').innerHTML=e.intervenciones.map(i=>`<div style="padding:4px 0;border-top:1px solid #234071">${reloj(i.t)} · V${i.vuelta} · ${i.motivo.replace(/</g,'&lt;')}</div>`).join('')||'<span class="n" style="color:#3fd17a;font-weight:700">Ninguna</span>';
 $('pose').textContent=e.pose?`x ${e.pose.x.toFixed(2)} · y ${e.pose.y.toFixed(2)} · θ ${((((e.pose.th||0)%360)+540)%360-180).toFixed(0)}° · ${(e.vel||0).toFixed(2)} m/s`:'sin datos';
 $('log').textContent=e.log.join('   ·   ');$('carpeta').textContent=e.carpeta?'Evidencia: '+e.carpeta:'';
 mapa(e)}
setInterval(actualizar,300);actualizar();
</script></body></html>"""


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--broker", default="localhost")
    ap.add_argument("--puerto", type=int, default=1883)
    ap.add_argument("--equipo", type=int, default=8)
    ap.add_argument("--vueltas", type=int, default=2, help="vueltas de la carrera (para el cronometro)")
    ap.add_argument("--web", type=int, default=8080, help="puerto de la pagina")
    ap.add_argument("--solo_ver", action="store_true", help="no manda largada ni banderas (carrera oficial)")
    a = ap.parse_args()
    tab = Tablero(a)
    print(f"Tablero en http://localhost:{a.web}  (broker {a.broker}:{a.puerto}, equipo {a.equipo})", flush=True)
    try:
        servidor(tab, a.web)
    except KeyboardInterrupt:
        pass
