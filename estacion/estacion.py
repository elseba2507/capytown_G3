#!/usr/bin/env python3
"""Programa de estacion (JetCobot) - capytown_G3. Un solo programa, el rol va por parametro.

    E1 carga A      E2 cambia A por B      E3 cambia B por C      E4 descarga C

Espera la solicitud del carrito por MQTT (granprix/estacion/N/solicitud), revisa que la pose este
en tolerancia (<= 4 cm y <= 6 deg), hace el cambio de pieza con las posiciones enseñadas, responde
en granprix/estacion/N/resultado y publica su estado (libre, intercambiando, falla) retenido.
Antes de que llegue el carrito se "prepara" (E1 ya tiene el cubo en la mano encima de la cuna),
asi el pit del brazo dura menos.

    python3 estacion.py --rol 2 --broker localhost            # brazo real
    python3 estacion.py --rol 2 --broker localhost --sim      # sin brazo (prueba)
"""
import argparse
import json
import math
import os
import threading
import time

import paho.mqtt.client as mqtt

# Posiciones enseñadas con los deslizadores (angulos J1..J6, grados).
# Bandeja y recepcion: 2/12 (Sebastian). Cuna: 3/12 (Nahim), con el brazo a 29 cm del centro
# del dock y la cuna a 11 cm del centro del carro, a ~10 cm de alto.
POSES = {
    "CASA":          [0.2, 0.0, -0.5, -1.0, -0.5, -44.1],
    "SOBRE_BANDEJA": [1.9, -47.8, -49.4, 17.4, 0.0, -45.7],
    "BANDEJA":       [1.9, -56.1, -49.4, 17.6, 0.1, -45.7],
    "SOBRE_CUNA":    [127.1, -4.3, -56.6, -36.4, 4.4, -5.4],     # 3,5 cm sobre la cuna
    "CUNA":          [127.2, 3.1, -87.4, -10.0, 4.3, -5.4],      # pinza alrededor del cubo
    "TOMAR_CUNA":    [127.2, 3.1, -87.4, -10.0, 4.3, -5.4],      # = CUNA
    "PASO_CUNA":     [127.1, -4.7, -36.5, -37.5, 4.7, -5.4],     # 8 cm sobre la cuna, espera aqui
    # soltar el cubo nuevo mas arriba de CUNA (entre CUNA y SOBRE_CUNA, que esta 3,5 cm arriba)
    # tomar el cubo de la bandeja mas arriba de BANDEJA (SOBRE_BANDEJA esta ~3,5 cm arriba)
    "BANDEJA_1CM":   [1.9, -53.6, -49.4, 17.5, 0.1, -45.7],      # ~1 cm sobre BANDEJA
    "BANDEJA_2CM":   [1.9, -51.1, -49.4, 17.5, 0.0, -45.7],      # ~2 cm sobre BANDEJA
    "CUNA_1CM":      [127.2, 0.9, -78.2, -17.9, 4.3, -5.4],      # ~1 cm sobre CUNA
    "CUNA_2CM":      [127.1, -1.3, -68.9, -25.8, 4.4, -5.4],     # ~2 cm sobre CUNA
    "CUNA_3CM":      [127.1, -3.5, -59.8, -33.6, 4.4, -5.4],     # ~3 cm sobre CUNA
    "CUNA_4CM":      [127.1, -4.4, -53.7, -36.6, 4.5, -5.4],     # ~4 cm sobre CUNA
    "SOBRE_RECEP":   [19.2, -73.8, -1.6, -2.5, 1.0, -46.0],
    "RECEP":         [19.3, -79.4, -1.6, -2.5, 1.3, -46.0],
}
# Posiciones extra enseñadas con ensenar.py (p. ej. BANDEJA2 para la segunda carga de E1): se guardan en
# poses_extra.json junto a este archivo y reemplazan o agregan a las de arriba.
EXTRA = os.path.join(os.path.dirname(os.path.abspath(__file__)), "poses_extra.json")
if os.path.exists(EXTRA):
    with open(EXTRA) as f:
        POSES.update(json.load(f))
ABIERTA, CERRADA = 100, 10
# Compensacion de la pose del carro (el reto pide compensar dx, dy, dth). Coordenadas del brazo (mm y
# grados) leidas con get_coords en CUNA el 3/12; la cuna esta 11 cm a la derecha del centro del carro.
CUNA_XYZ, CUNA_ROT = (-47.4, 163.4, 197.1), (176.1, 4.7, 42.2)
ALTURA = {"SOBRE_CUNA": 33.5, "TOMAR_CUNA": 0.0, "CUNA": 0.0, "CUNA_1CM": 10.0, "CUNA_2CM": 20.0, "CUNA_3CM": 30.0, "CUNA_4CM": 40.0}
# Tolerancia de llegada (grados). Exacta solo donde la pinza abre o cierra; en las posiciones
# "de paso" se manda la siguiente antes de frenar del todo (el pit dura menos).
EXACTA, PASO = 3.0, 12.0
PIEZA_TRAE = {1: None, 2: "A", 3: "B", 4: "C"}      # lo que el carrito trae a cada estacion
PIEZA_DEJA = {1: "A", 2: "B", 3: "C", 4: None}      # lo que la estacion le deja


# Cinematica del MyCobot 280 (DH del fabricante), para compensar por angulos en cualquier brazo
# (algunos no obedecen send_coords). Probada contra get_coords: difiere 2-3 mm.
DH = [(0, 131.22, 0, math.pi / 2), (-math.pi / 2, 0, -110.4, 0), (0, 0, -96, 0),
      (-math.pi / 2, 63.4, 0, math.pi / 2), (math.pi / 2, 75.05, 0, -math.pi / 2), (0, 45.6, 0, 0)]


def fk(q):
    """Posicion (x, y, z) en mm de la pinza para los angulos q (grados)."""
    M = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]
    for qi, (off, d, a, al) in zip(q, DH):
        th = math.radians(qi) + off
        ct, st, ca, sa = math.cos(th), math.sin(th), math.cos(al), math.sin(al)
        T = [[ct, -st * ca, st * sa, a * ct], [st, ct * ca, -ct * sa, a * st], [0, sa, ca, d], [0, 0, 0, 1]]
        M = [[sum(M[i][k] * T[k][j] for k in range(4)) for j in range(4)] for i in range(4)]
    return [M[0][3], M[1][3], M[2][3]]


def desplazar(q, dx, dy, dz=0.0, max_cambio=20.0):
    """Angulos para mover la pinza (dx, dy, dz) mm desde q, sin cambiar su inclinacion (J4 compensa J2+J3).
    Minimos cuadrados amortiguados, pasos chicos. Si haria falta mover mucho una articulacion (brazo casi
    estirado) corrige solo lo que puede sin pasar de max_cambio grados."""
    def con(v):
        b = list(q); b[0] += v[0]; b[1] += v[1]; b[2] += v[2]; b[3] -= v[1] + v[2]
        return b
    p0, v = fk(q), [0.0, 0.0, 0.0]
    obj = [p0[0] + dx, p0[1] + dy, p0[2] + dz]
    lam2 = 4.0
    for _ in range(30):
        pv = fk(con(v))
        e = [obj[i] - pv[i] for i in range(3)]
        if max(abs(x) for x in e) < 0.3:
            break
        J = []                                             # J[i][j] = d pos_i / d v_j  (mm por grado)
        for j in range(3):
            w = list(v); w[j] += 0.2
            pw = fk(con(w))
            for i in range(3):
                if j == 0:
                    J.append([0.0, 0.0, 0.0])
                J[i][j] = (pw[i] - pv[i]) / 0.2
        A = [[sum(J[i][k] * J[j][k] for k in range(3)) + (lam2 if i == j else 0) for j in range(3)] for i in range(3)]
        y = solve3(A, e)                                   # (J J^T + l^2 I) y = e ;  dv = J^T y
        dv = [sum(J[i][j] * y[i] for i in range(3)) for j in range(3)]
        dv = [max(-3.0, min(3.0, x)) for x in dv]          # pasos de a lo mas 3 grados
        nv = [v[i] + dv[i] for i in range(3)]
        if max(abs(nv[0]), abs(nv[1]), abs(nv[2]), abs(nv[1] + nv[2])) > max_cambio:
            break
        v = nv
    return [round(x, 2) for x in con(v)]


def solve3(A, b):
    M = [list(A[r]) + [b[r]] for r in range(3)]
    for c in range(3):
        m = max(range(c, 3), key=lambda r: abs(M[r][c])); M[c], M[m] = M[m], M[c]
        for r in range(3):
            if r != c and M[c][c]:
                f = M[r][c] / M[c][c]
                M[r] = [M[r][k] - f * M[c][k] for k in range(4)]
    return [M[i][3] / M[i][i] if M[i][i] else 0.0 for i in range(3)]


class BrazoSim:
    """Para probar sin JetCobot: solo espera un poco en cada movimiento."""
    def send_angles(self, a, v): time.sleep(0.6)
    def get_angles(self): return self.ultimo
    def set_gripper_value(self, v, s): pass
    def power_on(self): pass
    ultimo = None


class Estacion:
    def __init__(self, a):
        self.a, self.rol, self.vel, self.equipo = a, a.rol, a.vel, a.equipo
        self.num = a.num or a.rol             # numero de estacion que escucha (por defecto = rol)
        self.base = f"granprix/estacion/{self.num}"
        if a.sim:
            self.mc = BrazoSim()
        else:
            from pymycobot.mycobot import MyCobot
            self.mc = MyCobot(a.puerto, 1000000)
            time.sleep(0.5)
        self.mc.power_on()
        time.sleep(1)
        self.ocupada = False
        self.n_pit = 0                        # --alternar: pits hechos (par: entrega el de la bandeja)
        self.descargas = 0                    # E4: cuantos cubos solto ya (cada vez en otro lugar)
        self.tiene_cubo = False
        self.cargas = 0                       # E1: cuantos cubos tomo ya (cada vuelta toma de otra bandeja)
        self.delta = (0.0, 0.0)
        self.tiempos = []
        self.cli = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=f"estacion{a.rol}")
        self.cli.will_set(f"{self.base}/estado", json.dumps({"v": 1, "estado": "OFFLINE"}), qos=1, retain=True)
        self.cli.on_connect = lambda c, u, f, rc, p=None: c.subscribe(f"{self.base}/solicitud", qos=1)
        self.cli.on_message = self.mensaje
        self.cli.connect(a.broker, 1883, keepalive=5)
        self.cli.loop_start()
        self.estado("libre")
        self.ir("CASA")
        self.preparar()
        print(f"estacion E{self.num} lista, rol {self.rol} (broker {a.broker})", flush=True)

    # ---- movimientos ----
    def ir(self, nombre, tol=EXACTA, t_max=8.0, objetivo=None):
        objetivo = objetivo or POSES[nombre]
        t_ini = time.time()
        self.mc.send_angles(objetivo, self.vel)
        if isinstance(self.mc, BrazoSim):
            self.mc.ultimo = objetivo
            return
        t0, previo = time.time(), None
        while time.time() - t0 < t_max:
            time.sleep(0.1)
            a = self.mc.get_angles()
            if not (isinstance(a, list) and len(a) == 6):
                continue
            dif = max(abs(x - y) for x, y in zip(a, objetivo))
            quieto = previo is not None and max(abs(x - y) for x, y in zip(a, previo)) < 0.3
            previo = a
            # de paso: basta acercarse. Exacta (abre/cierra pinza): ademas tiene que estar QUIETO,
            # a 100 de velocidad a 3 grados todavia va bajando y agarraba el cubo muy arriba.
            if (tol > EXACTA and dif < tol) or (tol <= EXACTA and dif < tol and quieto):
                self.tiempos.append(f"{nombre} {time.time() - t_ini:.1f}")
                return
        print(f"  aviso: {nombre} no llego en {t_max} s", flush=True)

    def pinza(self, valor, espera):
        # El brazo pierde una orden que llega pegada a la de la pinza: siempre una pausa despues.
        if valor == ABIERTA:                           # --abrir N: abre menos (no toca los cubos de al lado)
            valor = getattr(self.a, "abrir", ABIERTA) or ABIERTA
        self.mc.set_gripper_value(valor, 100)          # pinza a maxima velocidad
        time.sleep(max(espera, 0.15))

    def correccion(self, pose):
        """Cuanto se movio la cuna (mm, en ejes del brazo) porque el carro no paro justo en el dock.
        dx: el carro paro adelante; dy: paro a su izquierda (lejos del brazo); dth: girado a la izquierda."""
        dx, dy, dth = pose.get("dx", 0.0), pose.get("dy", 0.0), math.radians(pose.get("dth", 0.0))
        adelante = dx + 0.11 * math.sin(dth)               # la cuna esta a 11 cm a la derecha del centro
        cuna = fk(POSES["TOMAR_CUNA"])                     # donde esta la cuna para ESTE brazo (sus poses)
        r = math.hypot(cuna[0], cuna[1])
        izq = (cuna[0] / r, cuna[1] / r)                   # del brazo hacia el carro = izquierda del carro
        frente = (izq[1], -izq[0])                         # 90 grados a la derecha de "izquierda"
        cx = 1000 * (adelante * frente[0] + dy * izq[0])
        cy = 1000 * (adelante * frente[1] + dy * izq[1])
        lim = 45.0                                         # nunca mas de 4,5 cm (seguridad)
        return (max(-lim, min(lim, cx)), max(-lim, min(lim, cy)))

    def ir_cuna(self, nombre, tol=EXACTA):
        """Como ir(), pero en la cuna corrige por la pose del carro (si --compensar y vale la pena).
        Corrige por angulos con la cinematica del brazo (sirve aunque el brazo no obedezca send_coords)."""
        cx, cy = self.delta
        if not self.a.compensar or math.hypot(cx, cy) < 3.0:
            return self.ir(nombre, tol)
        return self.ir(nombre + "*", tol, objetivo=desplazar(POSES[nombre], cx, cy))

    def arriba_de(self, lugar, bajando):
        """--por_arriba: entre la cuna y un lugar de la mesa el brazo viaja ALTO.
        Bajando: gira la base con el brazo alto (como en PASO_CUNA), avanza alto hasta ~5 cm sobre la
        posicion de arriba del lugar y recien ahi baja recto. Subiendo: el mismo camino al reves.
        Asi el cubo no roza la camara del carro ni barre los otros cubos de la mesa."""
        if not getattr(self.a, "por_arriba", False):
            return
        alto = list(POSES["PASO_CUNA"]); alto[0] = POSES["SOBRE_" + lugar][0]
        sobre = POSES["SOBRE_" + lugar]; p0 = fk(sobre); encima = sobre
        for dz in (30, 20, 10):                # lo mas alto posible SIN correrse de lado (cerca del limite
            q = desplazar(sobre, 0, 0, dz, max_cambio=60)   # del brazo, subir lo tira hacia la base)
            p = fk(q)
            if math.hypot(p[0] - p0[0], p[1] - p0[1]) <= 5:
                encima = q
                break
        pasos = [("ALTO_" + lugar, alto), ("ENCIMA_" + lugar, encima)]
        for nombre, q in (pasos if bajando else pasos[::-1]):
            self.ir(nombre, 6.0, objetivo=q)       # 6 grados: llega de verdad, no corta por abajo

    def recto(self, nombre, desde, hasta, tol=EXACTA, paso=15.0, tol_paso=5.0):
        """Sube o baja RECTO (mismo x, y) de 'desde' a 'hasta' en tramos de ~1,5 cm.
        Con un solo send_angles cada articulacion termina a su tiempo y la pinza hace una curva:
        en la bajada de 6 cm se hundia hasta ~2 cm bajo el punto de agarre y se corria ~1,5 cm
        de lado (golpeaba la mesa y empujaba los cubos)."""
        bajando = fk(desde)[2] > fk(hasta)[2]
        bajo = hasta if bajando else desde
        h = abs(fk(desde)[2] - fk(hasta)[2])
        n = max(1, round(h / paso))
        zs = [h * i / n for i in range(1, n)]
        for i, z in enumerate(zs[::-1] if bajando else zs):
            self.ir(f"{nombre}~{i + 1}", tol_paso, objetivo=desplazar(bajo, 0, 0, z, max_cambio=90))
        self.ir(nombre, tol, objetivo=hasta)

    def tomar(self, lugar):                  # llega con la pinza ya abierta
        destino = lugar
        if lugar == "BANDEJA" and self.a.alto_bandeja:    # --alto_bandeja 1 o 2: agarra mas arriba
            destino = f"BANDEJA_{self.a.alto_bandeja}CM"
        self.arriba_de(lugar, True)
        if getattr(self.a, "por_arriba", False):          # baja y sube RECTO (no empuja cubos ni toca la mesa)
            self.ir("SOBRE_" + lugar, 5.0)
            self.recto(destino, POSES["SOBRE_" + lugar], POSES[destino])
            self.pinza(CERRADA, self.a.t_cerrar)
            self.recto("SOBRE_" + lugar, POSES[destino], POSES["SOBRE_" + lugar], 6.0)
        else:
            self.ir("SOBRE_" + lugar, PASO); self.ir(destino)
            self.pinza(CERRADA, self.a.t_cerrar)
            self.ir("SOBRE_" + lugar, 8.0)
        self.arriba_de(lugar, False)

    def dejar(self, lugar):
        destino = lugar
        if lugar == "CUNA" and self.a.alto_cuna:          # --alto_cuna 1..4: suelta mas arriba
            destino = f"CUNA_{self.a.alto_cuna}CM"
        if lugar == "BANDEJA" and self.a.alto_bandeja:    # --alternar: deja a la altura a la que agarra
            destino = f"BANDEJA_{self.a.alto_bandeja}CM"
        mover = self.ir_cuna if lugar == "CUNA" else self.ir
        # --demo: para SOLTAR no espera a que el brazo quede quieto (la pausa de 0,3 s antes de abrir basta)
        tol_suelta = 4.0 if getattr(self.a, "demo", False) else EXACTA
        if lugar != "CUNA":
            self.arriba_de(lugar, True)
        if lugar != "CUNA" and getattr(self.a, "por_arriba", False):
            # mesa: baja RECTO y suelta --soltar_alto mm arriba del punto de agarre (no golpea la mesa)
            sobre = POSES["SOBRE_" + lugar]
            suelta = desplazar(POSES[destino], 0, 0, getattr(self.a, "soltar_alto", 0), max_cambio=30)
            self.ir("SOBRE_" + lugar, 5.0)
            self.recto("SUELTA_" + lugar, sobre, suelta, tol_suelta)
            time.sleep(0.3); self.pinza(ABIERTA, getattr(self.a, "t_abrir", 1.0))
            self.recto("SOBRE_" + lugar, suelta, sobre, 6.0)     # sube recto: los dedos no arrastran el cubo
            self.arriba_de(lugar, False)
            return
        arriba = "PASO_CUNA" if lugar == "CUNA" and self.a.alto_cuna >= 3 else "SOBRE_" + lugar
        (self.ir if arriba == "PASO_CUNA" else mover)(arriba, PASO); mover(destino, tol_suelta)
        time.sleep(0.3); self.pinza(ABIERTA, getattr(self.a, "t_abrir", 1.0))
        (self.ir if arriba == "PASO_CUNA" else mover)(arriba, 6.0)         # la pinza ya salio del cubo
        if lugar != "CUNA":
            self.arriba_de(lugar, False)

    def soltar_en_recep(self):
        lugar = "SOBRE_RECEP"
        if self.rol == 4:                    # E4: cada descarga en otro lugar (SOBRE_RECEP2..4 si estan enseñadas)
            lugares = [r for r in ("SOBRE_RECEP", "SOBRE_RECEP2", "SOBRE_RECEP3", "SOBRE_RECEP4") if r in POSES]
            lugar = lugares[min(self.descargas, len(lugares) - 1)]
            self.descargas += 1
            print(f"  descarga {self.descargas}: suelta en {lugar}", flush=True)
        self.ir(lugar, 6.0)                  # lo suelta desde ~2 cm, sin esperar a que el brazo quede quieto
        self.pinza(ABIERTA, 0.3)

    def sacar_de_cuna(self):                 # preparar ya dejo la pinza abierta
        self.ir_cuna("SOBRE_CUNA", PASO); self.ir_cuna("TOMAR_CUNA")
        self.pinza(CERRADA, self.a.t_cerrar)
        if getattr(self.a, "por_arriba", False):         # primero sube recto ~5 cm con el cubo: no roza la camara
            self.ir("SUBE_CUNA", PASO, objetivo=desplazar(POSES["TOMAR_CUNA"], 0, 0, 53, max_cambio=45))
        self.ir("PASO_CUNA", PASO)

    def preparar(self):
        """Antes de que llegue el carrito (no cuenta en el pit)."""
        time.sleep(0.3); self.pinza(ABIERTA, 1.0)
        if self.rol == 1 and not self.a.alternar and not self.a.demo:   # espera con el cubo A en la mano
            # 1.a carga de BANDEJA, 2.a de BANDEJA2, 3.a de BANDEJA3, 4.a de BANDEJA4 (si estan enseñadas): sin humanos
            lugares = [b for b in ("BANDEJA", "BANDEJA2", "BANDEJA3", "BANDEJA4") if b in POSES and "SOBRE_" + b in POSES]
            if self.cargas >= len(lugares):               # ya no quedan cubos: espera vacio
                print("  sin cubos para cargar: espera con la pinza vacia", flush=True)
                self.tiene_cubo = False
                self.ir("PASO_CUNA")
                return
            lugar = lugares[self.cargas]
            self.cargas += 1
            print(f"  carga {self.cargas}: toma el cubo de {lugar}", flush=True)
            self.tomar(lugar); self.ir("PASO_CUNA")
            self.tiene_cubo = True
        else:
            self.ir("PASO_CUNA")
        # espera ALTO (8 cm): la cuna llega con el carro y no debe chocar con la pinza

    def vuelta_demo(self, k, cambios=True, pausa=0.0):
        """Demo con un brazo: una carrera E1 -> E4 sobre la cuna con cubos distintos.
        E1 pone el cubo del lugar k; E2 lo quita (lo devuelve a su lugar) y pone el del lugar k+1;
        E3 igual con el siguiente; E4 solo quita. Al final cada cubo queda donde estaba."""
        L = [b for b in ("BANDEJA", "BANDEJA2", "BANDEJA3", "BANDEJA4") if b in POSES and "SOBRE_" + b in POSES]
        c0, c1, c2 = (L[(k + i) % len(L)] for i in range(3))
        print(f"  E1 pone: toma el cubo de {c0} y lo deja en la cuna", flush=True)
        self.tomar(c0); self.dejar("CUNA"); time.sleep(pausa)
        ultimo = c0
        if cambios:
            for e, nuevo in (("E2", c1), ("E3", c2)):
                print(f"  {e} quita y pone: el de la cuna vuelve a {ultimo}, deja el de {nuevo} en la cuna", flush=True)
                self.sacar_de_cuna(); self.dejar(ultimo)
                self.tomar(nuevo); self.dejar("CUNA"); time.sleep(pausa)
                ultimo = nuevo
        print(f"  E4 quita: saca el cubo de la cuna y lo devuelve a {ultimo}", flush=True)
        self.sacar_de_cuna(); self.dejar(ultimo)

    def pit(self):
        if self.a.demo:              # demo: cada llegada del carro = una vuelta con los 4 roles
            lugares = [b for b in ("BANDEJA", "BANDEJA2", "BANDEJA3", "BANDEJA4") if b in POSES and "SOBRE_" + b in POSES]
            k = self.n_pit % len(lugares)
            print(f"  DEMO vuelta {self.n_pit + 1}: posicion {lugares[k]}", flush=True)
            self.vuelta_demo(k, cambios=not self.a.sin_cambios, pausa=self.a.pausa)
            self.n_pit += 1
            return
        if self.a.alternar:          # sin reponer cubos: el que llega va al lugar libre y se entrega el otro
            libre, lleno = ("RECEP", "BANDEJA") if self.n_pit % 2 == 0 else ("BANDEJA", "RECEP")
            print(f"  pit {self.n_pit + 1}: cuna -> {libre}, {lleno} -> cuna", flush=True)
            self.sacar_de_cuna(); self.dejar(libre)
            self.tomar(lleno); self.dejar("CUNA")
            self.n_pit += 1
            return
        if self.rol == 1:
            if self.tiene_cubo:
                self.dejar("CUNA")
        elif self.rol in (2, 3):
            self.sacar_de_cuna(); self.soltar_en_recep()
            self.tomar("BANDEJA"); self.dejar("CUNA")
        else:
            self.sacar_de_cuna(); self.soltar_en_recep()

    # ---- mensajes ----
    def estado(self, e):
        self.cli.publish(f"{self.base}/estado", json.dumps({"v": 1, "ts": time.time(), "estado": e}),
                         qos=1, retain=True)

    def resultado(self, d, ok, t_pit, motivo=""):
        msg = {"v": 1, "ts": time.time(), "equipo": d.get("equipo"), "id": d.get("id"), "ok": ok,
               "pieza_recibida": PIEZA_TRAE[self.rol] if ok else None,
               "pieza_entregada": PIEZA_DEJA[self.rol] if ok else None, "t_pit": round(t_pit, 2)}
        if motivo:
            msg["motivo"] = motivo
        self.cli.publish(f"{self.base}/resultado", json.dumps(msg), qos=1)

    def mensaje(self, cli, ud, m):
        try:
            d = json.loads(m.payload)
        except ValueError:
            return
        if self.equipo and d.get("equipo") != self.equipo:
            return                                        # solo el equipo con turno
        p = d.get("pose", {})
        err, ang = math.hypot(p.get("dx", 9), p.get("dy", 9)) * 100, abs(p.get("dth", 99))
        print(f"SOLICITUD equipo {d.get('equipo')}: dx {p.get('dx', 0) * 100:+.1f} cm  dy {p.get('dy', 0) * 100:+.1f} cm"
              f"  dth {p.get('dth', 0):+.1f} deg", flush=True)
        if self.ocupada:
            return
        if err > 4.0 or ang > 6.0:
            print(f"  RECHAZO: fuera de tolerancia ({err:.1f} cm, {ang:.1f} deg)", flush=True)
            self.resultado(d, False, 0.0, "fuera de tolerancia")
            return
        threading.Thread(target=self.atender, args=(d,), daemon=True).start()

    def atender(self, d):
        self.ocupada = True
        self.estado("intercambiando")
        t0 = time.time()
        self.tiempos = []
        self.delta = self.correccion(d.get("pose", {}))
        if self.a.compensar:
            print(f"  compensacion de la cuna: {self.delta[0]:+.0f} mm, {self.delta[1]:+.0f} mm", flush=True)
        try:
            self.pit()
            t = time.time() - t0
            self.resultado(d, True, t)
            self.estado("libre")
            print(f"  ok, pit del brazo {t:.1f} s   ({', '.join(self.tiempos)})", flush=True)
        except Exception as e:
            self.resultado(d, False, time.time() - t0, str(e))
            self.estado("falla")
            print(f"  FALLA: {e}", flush=True)
        self.ocupada = False
        self.preparar()                                   # listo para la siguiente vuelta


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--rol", type=int, required=True, choices=[1, 2, 3, 4])
    ap.add_argument("--broker", default="localhost")
    ap.add_argument("--equipo", type=int, default=8, help="0 = acepta cualquier equipo")
    ap.add_argument("--puerto", default="/dev/ttyUSB0")
    ap.add_argument("--vel", type=int, default=100)
    ap.add_argument("--sim", action="store_true")
    ap.add_argument("--alto_bandeja", type=int, default=0, choices=[0, 1, 2],
                    help="cm mas arriba de BANDEJA donde agarra el cubo (0 = en BANDEJA)")
    ap.add_argument("--num", type=int, default=0, choices=[0, 1, 2, 3, 4],
                    help="numero de estacion que escucha si no es el del rol (prueba: --rol 2 --num 1)")
    ap.add_argument("--t_cerrar", type=float, default=1.0,
                    help="segundos que espera con la pinza cerrandose antes de subir (antes 0.6)")
    ap.add_argument("--compensar", action="store_true",
                    help="corrige la posicion de la cuna segun dx, dy, dth del carro (send_coords)")
    ap.add_argument("--alto_cuna", type=int, default=0, choices=[0, 1, 2, 3, 4],
                    help="cm mas arriba de CUNA donde suelta el cubo nuevo (0 = en CUNA)")
    ap.add_argument("--alternar", action="store_true",
                    help="cada pit: el cubo de la cuna va al lugar libre (recepcion o bandeja) y el otro a la cuna")
    ap.add_argument("--abrir", type=int, default=100, help="cuanto abre la pinza (100 = todo; 50-70 = menos)")
    ap.add_argument("--t_abrir", type=float, default=1.0, help="segundos que espera con la pinza abriendose")
    ap.add_argument("--soltar_alto", type=float, default=15.0,
                    help="--por_arriba: mm sobre el punto de agarre donde suelta el cubo en la mesa")
    ap.add_argument("--por_arriba", action="store_true",
                    help="gira la base con el brazo alto antes de bajar a la bandeja (no roza el carro)")
    ap.add_argument("--demo", action="store_true",
                    help="demo con un brazo: en cada pit hace los 4 roles (E1 carga, E2 y E3 cambian, E4 descarga)")
    ap.add_argument("--sin_cambios", action="store_true", help="--demo sin E2 ni E3")
    ap.add_argument("--pausa", type=float, default=0.0, help="--demo: segundos quieto entre roles")
    est = Estacion(ap.parse_args())
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        est.estado("OFFLINE")
        time.sleep(0.3)
