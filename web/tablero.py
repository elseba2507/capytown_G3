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

LADO = 2.0          # metros: E1 (0,0), E2 (2,0), E3 (2,2), E4 (0,2), sentido antihorario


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
                self.responder(PAGINA.replace("__LADO__", str(LADO)), "text/html")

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
<title>capytown_G3 · Tablero</title>
<style>
:root{--fondo:#f4f5f7;--carta:#fff;--texto:#1d2330;--suave:#6b7280;--linea:#e3e6eb;
--verde:#1f9d55;--rojo:#d64545;--ambar:#d98a00;--azul:#2f6fdb}
*{box-sizing:border-box}body{margin:0;font-family:system-ui,-apple-system,Segoe UI,Roboto,sans-serif;
background:var(--fondo);color:var(--texto)}
header{display:flex;align-items:center;gap:16px;padding:14px 22px;background:var(--carta);border-bottom:1px solid var(--linea)}
header h1{font-size:18px;margin:0;font-weight:700}header .eq{color:var(--suave);font-size:14px}
.pills{margin-left:auto;display:flex;gap:8px}
.pill{font-size:13px;padding:4px 10px;border-radius:99px;background:#eef0f3;color:var(--suave)}
.pill.ok{background:#e3f4ea;color:var(--verde)}.pill.mal{background:#fbe6e6;color:var(--rojo)}
main{display:grid;grid-template-columns:1.15fr 1fr;gap:16px;padding:16px 22px;max-width:1300px;margin:auto}
.carta{background:var(--carta);border:1px solid var(--linea);border-radius:12px;padding:16px}
.carta h2{font-size:13px;text-transform:uppercase;letter-spacing:.05em;color:var(--suave);margin:0 0 10px}
.reloj{font-size:64px;font-weight:700;font-variant-numeric:tabular-nums;line-height:1}
.fila{display:flex;gap:22px;align-items:flex-end;flex-wrap:wrap}
.dato .v{font-size:28px;font-weight:700;font-variant-numeric:tabular-nums}.dato .e{font-size:12px;color:var(--suave)}
.botones{display:flex;gap:10px;flex-wrap:wrap;margin-top:16px}
button{font:inherit;font-weight:700;border:0;border-radius:10px;padding:14px 20px;cursor:pointer;color:#fff}
button:disabled{opacity:.35;cursor:not-allowed}
.b-iniciar{background:var(--verde);font-size:18px;padding:14px 30px}.b-estop{background:var(--rojo);font-size:18px;padding:14px 30px}
.b-reanudar{background:var(--azul)}.b-int{background:var(--ambar)}.b-fin{background:#5b6270}
.estado{margin-top:12px;font-size:15px;font-weight:600}
.estaciones{display:grid;grid-template-columns:repeat(4,1fr);gap:10px}
.est{border:1px solid var(--linea);border-radius:10px;padding:10px;text-align:center}
.est .n{font-weight:700;font-size:18px}.est .s{font-size:13px;margin:4px 0;color:var(--suave)}
.est .t{font-size:13px;font-variant-numeric:tabular-nums}
.est.pit{border-color:var(--ambar);background:#fff7e6}.est.off{opacity:.55}
table{width:100%;border-collapse:collapse;font-size:14px;font-variant-numeric:tabular-nums}
td,th{padding:5px 6px;border-bottom:1px solid var(--linea);text-align:left}th{color:var(--suave);font-weight:600;font-size:12px}
.ok{color:var(--verde)}.no{color:var(--rojo)}
.log{font-family:ui-monospace,Consolas,monospace;font-size:12.5px;color:#374151;white-space:pre-line;max-height:230px;overflow:auto}
.dos{display:grid;grid-template-columns:1fr 1fr;gap:16px}
svg text{font-size:.13px;font-family:system-ui,sans-serif;fill:#374151;font-weight:600}
#cuenta{position:fixed;inset:0;background:rgba(20,24,32,.82);display:none;align-items:center;justify-content:center;
color:#fff;font-size:180px;font-weight:800;z-index:9}
@media (max-width:900px){main{grid-template-columns:1fr}.dos{grid-template-columns:1fr}}
</style></head><body>
<header><h1>capytown_G3 · GranPrix Delivery</h1><span class="eq" id="eq"></span>
<div class="pills"><span class="pill" id="p-broker">broker</span><span class="pill" id="p-carro">carro</span>
<span class="pill" id="p-fase">fase</span></div></header>
<main>
<section style="display:flex;flex-direction:column;gap:16px">
 <div class="carta">
  <h2>Carrera</h2>
  <div class="fila"><div class="reloj" id="reloj">00:00.0</div>
   <div class="dato"><div class="v" id="vuelta">–</div><div class="e">vuelta</div></div>
   <div class="dato"><div class="v" id="nint">0</div><div class="e">intervenciones</div></div>
   <div class="dato"><div class="v" id="nrei">0</div><div class="e">reintentos de acople</div></div></div>
  <div class="estado" id="estado">–</div>
  <div class="botones">
   <button class="b-iniciar" id="b-iniciar" onclick="iniciar()">INICIAR</button>
   <button class="b-estop" id="b-estop" onclick="enviar('estop')">E-STOP</button>
   <button class="b-reanudar" id="b-reanudar" onclick="enviar('reanudar')">REANUDAR</button>
   <button class="b-int" onclick="intervencion()">+1 INTERVENCIÓN</button>
   <button class="b-fin" id="b-fin" onclick="if(confirm('¿Terminar la carrera?'))enviar('fin')">FIN</button>
  </div>
 </div>
 <div class="carta"><h2>Estaciones</h2><div class="estaciones" id="estaciones"></div></div>
 <div class="dos">
  <div class="carta"><h2>Vueltas</h2><table><thead><tr><th>Vuelta</th><th>Tiempo</th></tr></thead><tbody id="t-vueltas"></tbody></table></div>
  <div class="carta"><h2>Pits (respuesta de la estación)</h2><table><thead><tr><th>V</th><th>Est.</th><th>Tiempo</th><th></th></tr></thead><tbody id="t-pits"></tbody></table></div>
 </div>
</section>
<section style="display:flex;flex-direction:column;gap:16px">
 <div class="carta"><h2>Pista</h2>
  <svg id="mapa" viewBox="-0.45 -2.45 2.9 2.9" style="width:100%;max-height:420px">
   <rect x="0" y="-2" width="2" height="2" fill="none" stroke="#c9ced6" stroke-width=".03" stroke-dasharray=".08 .05"/>
   <g id="docks"></g><g id="carro"></g></svg>
  <div class="e" id="pose" style="font-size:13px;color:var(--suave)"></div>
 </div>
 <div class="carta"><h2>Intervenciones</h2><table><thead><tr><th>t</th><th>V</th><th>Motivo</th></tr></thead><tbody id="t-int"></tbody></table></div>
 <div class="carta"><h2>Mensajes</h2><div class="log" id="log"></div><div id="carpeta" style="font-size:12px;color:var(--suave);margin-top:8px"></div></div>
</section>
</main>
<div id="cuenta"></div>
<script>
const L=__LADO__, D=[[0,0],[L,0],[L,L],[0,L]];
const $=id=>document.getElementById(id);
function reloj(s){const m=Math.floor(s/60),r=(s-m*60).toFixed(1);return String(m).padStart(2,'0')+':'+r.padStart(4,'0')}
async function enviar(a,datos){await fetch('/'+a,{method:'POST',body:JSON.stringify(datos||{})});actualizar()}
function iniciar(){const c=$('cuenta');let n=3;c.style.display='flex';c.textContent=n;
 const it=setInterval(()=>{n--;if(n>0){c.textContent=n}else if(n==0){c.textContent='¡YA!';enviar('iniciar')}
 else{clearInterval(it);c.style.display='none'}},1000)}
function intervencion(){const m=prompt('Motivo de la intervención (ej.: acomodé el carro en E3):');if(m!==null)enviar('intervencion',{motivo:m})}
let docks='';D.forEach((p,i)=>{docks+=`<circle cx="${p[0]}" cy="${-p[1]}" r=".09" fill="#eef0f3" stroke="#9aa2ae" stroke-width=".015" id="d${i+1}"/>`+
 `<text x="${p[0]+(i==1||i==2?.13:-.33)}" y="${-p[1]+(i<2?.25:-.15)}">E${i+1}</text>`});$('docks').innerHTML=docks;
async function actualizar(){
 let e;try{e=await (await fetch('/estado')).json()}catch(x){$('p-broker').className='pill mal';$('p-broker').textContent='sin tablero';return}
 $('eq').textContent='Equipo '+e.equipo+' · broker '+e.broker;
 $('p-broker').className='pill '+(e.conectado?'ok':'mal');$('p-broker').textContent=e.conectado?'broker conectado':'sin broker';
 $('p-carro').className='pill '+(e.carro_vivo?'ok':'mal');$('p-carro').textContent=e.carro_vivo?'carro en línea':'carro sin señal';
 $('p-fase').textContent='fase: '+e.fase;
 $('reloj').textContent=reloj(e.t);$('vuelta').textContent=e.t||e.vueltas.length?e.vuelta+' / '+e.vueltas_meta:'–';
 $('nint').textContent=e.intervenciones.length;$('nrei').textContent=e.reintentos;
 let est;if(!e.conectado)est='⚠️ Sin conexión con el broker';
 else if(!e.autorizado)est='🛑 E-STOP: carro detenido';else if(e.bandera=='roja')est='🛑 Bandera roja';
 else if(e.fase!='carrera'&&!e.t)est='Listo para la largada';else if(!e.corriendo)est='🏁 Carrera terminada';
 else if(e.en_pit.length)est='🔧 En pit: E'+e.en_pit.join(', E');else est='🚗 En carrera';
 $('estado').textContent=est;
 $('b-iniciar').disabled=e.solo_ver||e.corriendo;$('b-estop').disabled=e.solo_ver||!e.autorizado;
 $('b-reanudar').disabled=e.solo_ver||e.autorizado;$('b-fin').disabled=e.solo_ver||!e.corriendo;
 let h='';for(const n of [1,2,3,4]){const s=e.estaciones[n],pit=e.en_pit.includes(n),off=s.estado=='OFFLINE'||s.estado=='?';
  h+=`<div class="est ${pit?'pit':''} ${off?'off':''}"><div class="n">E${n}</div><div class="s">${pit?'en pit':s.estado}</div>`+
  `<div class="t">${s.ultimo!=null?'último pit '+s.ultimo+' s':'&nbsp;'}</div></div>`;
  $('d'+n).setAttribute('fill',pit?'#ffd98a':'#eef0f3')}
 $('estaciones').innerHTML=h;
 $('t-vueltas').innerHTML=e.vueltas.map(v=>`<tr><td>${v.n}</td><td>${reloj(v.t)}</td></tr>`).join('')||'<tr><td colspan=2 style="color:#9aa2ae">—</td></tr>';
 $('t-pits').innerHTML=e.pits.slice().reverse().map(p=>`<tr><td>${p.vuelta}</td><td>E${p.est}</td><td>${p.t} s</td><td class="${p.ok?'ok':'no'}">${p.ok?'ok':'rechazo'}</td></tr>`).join('')||'<tr><td colspan=4 style="color:#9aa2ae">—</td></tr>';
 $('t-int').innerHTML=e.intervenciones.map(i=>`<tr><td>${reloj(i.t)}</td><td>${i.vuelta}</td><td>${i.motivo}</td></tr>`).join('')||'<tr><td colspan=3 style="color:#9aa2ae">ninguna 🎉</td></tr>';
 if(e.pose){const p=e.pose,th=(((p.th||0)%360)+540)%360-180;$('carro').innerHTML=`<g transform="translate(${p.x},${-p.y}) rotate(${-th})">`+
  `<rect x="-.12" y="-.09" width=".24" height=".18" rx=".03" fill="${e.carro_vivo?'#2f6fdb':'#9aa2ae'}"/><path d="M.12 0 L.2 0" stroke="#2f6fdb" stroke-width=".03"/></g>`;
  $('pose').textContent=`x ${p.x.toFixed(2)} m · y ${p.y.toFixed(2)} m · θ ${th.toFixed(0)}° · v ${(e.vel||0).toFixed(2)} m/s`}
 $('log').textContent=e.log.join('\n');$('carpeta').textContent=e.carpeta?'Evidencia: '+e.carpeta:'';
}
setInterval(actualizar,400);actualizar();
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
