#!/usr/bin/env python3
"""GranPrix capytown_G3 · Control: planificador de tramo + ejecutor.

Pose creida (x, y, th):
    th  = integral del giroscopio (/imu angular_velocity.z, menos su sesgo)
    x,y = avance de /odom proyectado con th
Planificador: desde la pose creida al dock siguiente
    phi = atan2(yd - y, xd - x) - th        L = hypot(xd - x, yd - y)
Escalas (real = escala * sensor), las corrige el estimador en cada pit:
    th += ca * (wz - sesgo) * dt          ds_real = cd * ds_odom
Ejecutor (lazo abierto respecto al mundo):
    gira hasta que th avance phi          (equivale a phi / ca en el giroscopio)
    avanza hasta recorrer L - freno       (equivale a L / cd en /odom), rumbo sostenido con th

Pit con tag: en cada parada junta /tag/pose (nodo camara_apriltag) del tag del dock (ID = estacion)
y reinicia la pose creida con la mediana. Si se dio ref_tags (lo que mide la camara con el robot
puesto perfecto en cada cruz: dist cm, lat cm, giro deg por tag), la pose sale de la diferencia con
esa referencia, y un tag torcido o corrido no importa. Sin referencia: el tag esta tag_dist delante
del dock y la camara cam_off delante del centro del robot.
v2.4: la posicion sale de la distancia y la direccion en que la camara ve el tag (estables). El rumbo es
el promedio de giroscopio (+ lo que se desvio en el tramo) y giro del tag; si difieren mas de tol_coh
(6 deg) se usa solo el giroscopio (un tag chico visto casi de frente a veces da la pose espejada).
v2.5: el giro frena t_pred (0.5 s) antes, porque el robot reacciona ~0.4 s tarde; tolerancia 3 deg
(la recta corrige el rumbo despues) y minimo 0.36 rad/s (con menos no arranca). Antes oscilaba 11-13 s.

v3.0 (carrera, -p mqtt:=true): espera la largada de Race Control, se detiene con bandera roja o sin
broker (vigilante), en cada pit pide el cambio de pieza a la estacion (solicitud con la pose) y espera
el resultado (si rechaza, lo vuelve a pedir hasta 2 veces), y publica eventos, vueltas y telemetria.
Sin mqtt funciona igual que v2.5. Necesita paho-mqtt solo si mqtt:=true.
v3.1: recalibracion en cada pit tras un tramo largo (como pide el reto): cd segun cuanto recorrio de mas o
de menos, ca segun cuanto se desvio el rumbo respecto al giro; filtro exponencial alfa 0.3 con paso
maximo 0.03 (ca: alfa 0.1 y paso 0.01, v3.2). Reintento mas corto (retrocede 12 cm, parada de 1.5 s). <log>_pits.csv: una fila por parada
con error antes y despues del acople, tiempo de pit, reintentos y escalas.
v3.3: con mqtt, antes de salir pide el pit de carga en E1 (la estacion 1 pone la pieza A).

Topicos: suscribe /odom, /imu, /tag/pose · publica /cmd_vel
Uso (desde la carpeta final/ del robot):
    python3 ejecutor.py --ros-args -p modo:=giro  -p log_csv:=ej_giro1.csv
    python3 ejecutor.py --ros-args -p modo:=recta -p log_csv:=ej_recta1.csv
    python3 ejecutor.py --ros-args -p modo:=cuadrado -p vueltas:=1 -p log_csv:=ej_cuad1.csv
    (lado del cuadrado o largo de la recta: -p lado:=1.5; por defecto 2.0 m como en la carrera)
    python3 ejecutor.py --ros-args -p modo:=tramo -p destino:=1 -p lado:=1.0 ...   (v3.4: un solo tramo recto
    de `lado` metros hasta la estacion `destino`, con acople y pit; el robot parte mirando hacia esa estacion)
    v3.6: -p tol_pos:=0.015 acople mas exigente (reintenta si queda a mas de 1,5 cm)
    v3.5: -p tramos:=2 encadena tramos: destino:=1 tramos:=2 sale de E4, pit en E1, gira y pit en E2
    (-p reset_manual:=true -p t_parada:=20.0: en cada parada se pone el robot sobre la cruz, como un pit)
    (r_giro 0.055 y desvio 0.035 por defecto: corrimiento lateral al girar y por tramo, medidos el 30/11)
    carrera: ... -p mqtt:=true -p broker:=10.42.0.1 -p equipo:=8   (clave MQTT en GRANPRIX_MQTT_CLAVE)
"""
import csv
import math
import time

import numpy as np

ESQUINAS = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]  # D1..D4 en unidades de lado, respecto a D1


def norm(a):
    return math.atan2(math.sin(a), math.cos(a))


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class Core:
    """Maquina de estados sin ROS: SESGO -> (GIRA -> AVANZA -> PARADA)* -> FIN."""

    def __init__(self, modo="cuadrado", vueltas=1, lado=2.0, v=0.10, w_max=0.5, cd=1.005, ca=1.03,
                 freno=0.027, kp_giro=3.0, w_min=0.36, tol_giro=math.radians(3.0), t_pred=0.5,
                 kp_rumbo=2.0, t_parada=2.0, t_sesgo=2.0, reset_manual=False, r_giro=0.055, desvio=0.035,
                 usar_tag=True, cam_off=0.12, tag_dist=0.40, ref_tags=None,
                 reintentos=2, tol_pos=0.04, tol_ang=math.radians(6.0), retro=0.12,
                 tol_coh=math.radians(6.0), estacion=False, t_estacion=30.0, rechazos=2,
                 alfa=0.3, paso_cal=0.03, t_par_reint=1.5, alfa_ca=0.1, paso_ca=0.01, destino=1, tramos=1):
        self.modo, self.v, self.w_max, self.cd, self.ca = modo, v, w_max, cd, ca
        self.docks = [(lado * a, lado * b) for a, b in ESQUINAS]
        self.freno, self.kp_giro, self.w_min, self.tol = freno, kp_giro, w_min, tol_giro
        self.t_pred, self.w_ahora = t_pred, 0.0   # el robot responde ~0.4 s tarde: se frena antes
        self.kp_rumbo, self.t_parada, self.t_sesgo = kp_rumbo, t_parada, t_sesgo
        self.reset_manual = reset_manual        # en cada parada una persona pone el robot sobre la cruz
        self.r_giro = r_giro                    # al girar, el centro queda corrido r_giro (m) hacia afuera del giro
        self.desvio = desvio                    # corrimiento lateral a la derecha por tramo (m): se apunta a la izquierda
        self.usar_tag, self.cam_off, self.tag_dist = usar_tag, cam_off, tag_dist
        r = list(ref_tags or [])                # [d1, l1, g1, d2, l2, g2, ...] en cm y grados
        self.ref = {k + 1: (r[3 * k] / 100, r[3 * k + 1] / 100, math.radians(r[3 * k + 2]))
                    for k in range(len(r) // 3)}
        self.lecturas = []                      # (dist, lat, giro) del tag del dock durante la parada
        self.pits = []                          # (dock, n, dx, dy, dth) medidos con el tag
        self.max_reint, self.tol_pos, self.tol_ang, self.retro = reintentos, tol_pos, tol_ang, retro
        self.tol_coh = tol_coh                  # maxima diferencia de rumbo camara vs giroscopio
        self.estacion, self.t_estacion = estacion, t_estacion   # con carrera: esperar a la estacion en el pit
        self.max_rech, self.rech = rechazos, 0  # la estacion puede rechazar: se vuelve a pedir hasta 2 veces
        self.pedido = None                      # solicitud por enviar a la estacion: (estacion, dx, dy, dth_deg)
        self.respuesta = None                   # None esperando, True ok, False rechazo (lo pone el nodo)
        self.eventos = []                       # ("pit_ok" | "reintento" | "sin_respuesta", estacion)
        self.vueltas = []                       # numero de vuelta cerrada (al terminar el pit en E1)
        self.alfa, self.paso_cal = alfa, paso_cal   # recalibracion: filtro exponencial con paso limitado
        self.alfa_ca, self.paso_ca = alfa_ca, paso_ca   # ca mas lento: su medicion depende del giro del tag (ruidoso)
        self.t_par_reint = t_par_reint          # parada mas corta despues de un reintento de acople
        self.giro_tramo = 0.0                   # giro creido al empezar el ultimo tramo largo
        self.err_creencia = None                # error de la pose creida antes del reset (m)
        self.inicial = False                    # pit de carga en E1 antes de la largada
        self.cals = []                          # (dock, cd, ca, cd_medido, ca_medido) en cada recalibracion
        self.en_pit, self.t_freno, self.pit_reg, self.reint_pit = False, 0.0, None, 0
        self.pits_reg = []                      # una fila por parada (para pits.csv)
        self.dudas = []                         # (dock, dth_tag_deg, dif_deg) giros del tag no usados
        self.L_tramo = 0.0                      # largo del ultimo tramo AVANZA hacia un dock
        self.reint = 0                          # reintentos de acople hechos en este dock
        self.acoples = []                       # (dock, n_reintento, error_cm, dth_deg) al pedir un reintento
        if modo == "giro":
            self.plan = [("GIRA", math.pi / 2)]
        elif modo == "recta":
            self.plan = [("AVANZA", lado)]
        elif modo == "tramo":                   # `tramos` tramos seguidos desde la esquina anterior a `destino`
            self.plan = [("IR", (destino - 1 + k) % 4) for k in range(max(1, tramos))]
        else:                                   # cuadrado: dock k -> dock k+1, parando en cada uno
            self.plan = [("IR", (k + 1) % 4) for k in range(4 * vueltas)]
        self.x = self.y = self.th = 0.0
        if modo == "tramo":                     # parte de la esquina anterior, mirando hacia la estacion destino
            (xa, ya), (xd, yd) = self.docks[(destino - 2) % 4], self.docks[destino - 1]
            self.x, self.y, self.th = xa, ya, math.atan2(yd - ya, xd - xa)
        self.estado, self.t, self.t_est = "SESGO", 0.0, 0.0
        self.sesgo_n, self.sesgo_sum, self.sesgo = 0, 0.0, 0.0
        self.s_prev = None                      # avance interno (m), sin los saltos de /odom
        self.s_raw = None                       # ultimo valor crudo de /odom
        self.par_n, self.par_sum = 0, 0.0       # muestras quietas en la parada para re-medir el sesgo
        self.llegadas = []                      # (dock, x, y, th) creidos al parar
        self.dock = 0

    # ---- sensores -------------------------------------------------------------
    def imu(self, wz, dt):
        if self.estado == "SESGO":
            self.sesgo_n += 1
            self.sesgo_sum += wz
            return
        self.w_ahora = self.ca * (wz - self.sesgo)
        self.th += self.w_ahora * dt
        # en la parada, con el robot quieto (sin tocarlo), el sesgo se vuelve a medir: deriva con la temperatura
        if self.estado == "PARADA" and self.t_est > 0.5 and abs(wz - self.sesgo) < 0.01:
            self.par_n += 1
            self.par_sum += wz

    def tag(self, ident, dist, lat, giro):
        """Una lectura de camara_apriltag: se usa solo en la parada y solo si es el tag de ese dock."""
        if self.estado == "PARADA" and self.t_est > 0.5 and ident == self.dock + 1:
            self.lecturas.append((dist, lat, giro))

    def _reset_con_tag(self):
        """Pose del robot respecto al dock (x adelante, y a la izquierda) desde la mediana de las lecturas.
        Del tag se usa sobre todo la distancia r y la direccion b en que la camara lo ve (estables).
        Su giro es ruidoso (1 pixel ~ 3.5 deg) y a veces sale espejado, asi que el rumbo se arma con:
          hg = giroscopio + lo que se desvio el robot en el tramo (lateral / largo del tramo)
          ht = giro del tag;  rumbo = promedio de ambos si difieren <= tol_coh, si no solo hg."""
        dist, lat, giro = np.median(np.array(self.lecturas), axis=0)
        psi = round(self.th / (math.pi / 2)) * (math.pi / 2)   # rumbo con que llego al dock
        xd, yd = self.docks[self.dock]
        ref = self.ref.get(self.dock + 1)
        if ref is None:                                     # tag ideal: tag_dist delante del dock, de frente
            ref = (self.tag_dist - self.cam_off, 0.0, 0.0)
        d0, l0, g0 = ref
        r, b = math.hypot(dist, lat), giro + math.atan2(lat, dist)

        def pose(h):                    # pose (xc, yc) si el rumbo respecto al dock es h
            g = g0 - h                  # hacia donde apunta la camara en el marco del tag
            la, di = r * math.sin(b - g), r * math.cos(b - g)
            f0 = (math.sin(g0), -math.cos(g0))              # adelante de la camara de referencia
            iz0 = (-math.cos(g0), -math.sin(g0))            # su izquierda
            du, dv = la - l0, di - d0
            dx, dy = du * f0[0] + dv * f0[1], du * iz0[0] + dv * iz0[1]
            return self.cam_off + dx - self.cam_off * math.cos(h), dy - self.cam_off * math.sin(h)

        hg = norm(self.th - psi)                            # rumbo segun el giroscopio
        th_creido = self.th
        xc_creido = math.cos(psi) * (self.x - xd) + math.sin(psi) * (self.y - yd)
        yc_creido = -math.sin(psi) * (self.x - xd) + math.cos(psi) * (self.y - yd)
        if self.L_tramo > 1.0:                              # tramo largo: el lateral dice cuanto se torcio
            hg += (pose(hg)[1] - yc_creido) / self.L_tramo
        ht = -(giro - g0)                                   # rumbo segun el giro del tag
        if abs(ht - hg) <= self.tol_coh:
            h = (hg + ht) / 2
        else:
            h = hg
            self.dudas.append((self.dock, math.degrees(ht), math.degrees(ht - hg)))
        xc, yc = pose(h)
        self.err_creencia = math.hypot(xc - xc_creido, yc - yc_creido)   # cuanto se habia equivocado la odometria
        if self.L_tramo > 1.0 and self.alfa > 0:           # recalibracion con el tramo que termino
            cd_m = self.cd * (self.L_tramo + xc - xc_creido) / self.L_tramo     # recorrio de mas o de menos
            dth = norm(psi + h - th_creido)                 # el rumbo real difiere del creido
            ca_m = self.ca * (self.giro_tramo + dth) / self.giro_tramo if abs(self.giro_tramo) > 0.8 else self.ca
            self.cd += self.alfa * clamp(cd_m - self.cd, -self.paso_cal, self.paso_cal)
            self.ca += self.alfa_ca * clamp(ca_m - self.ca, -self.paso_ca, self.paso_ca)
            self.cals.append((self.dock, self.cd, self.ca, cd_m, ca_m))
        self.x = xd + math.cos(psi) * xc - math.sin(psi) * yc
        self.y = yd + math.sin(psi) * xc + math.cos(psi) * yc
        self.th = psi + h
        self.pits.append((self.dock, len(self.lecturas), xc, yc, h))
        self.L_tramo = 0.0

    def odom(self, s):
        """s = avance acumulado segun /odom (m, con signo: + hacia adelante)."""
        if self.s_raw is None:
            self.s_raw, self.s_prev = s, 0.0
            return
        d = s - self.s_raw
        self.s_raw = s
        if abs(d) > 0.3:                        # salto de /odom (p. ej. el ESP32 se reinicio): se ignora
            return
        self.s_prev += d
        if self.estado != "SESGO":
            ds = self.cd * d
            self.x += ds * math.cos(self.th)
            self.y += ds * math.sin(self.th)

    # ---- control --------------------------------------------------------------
    def _siguiente(self):
        if not self.plan:
            self.estado = "FIN"
            return
        tipo, arg = self.plan.pop(0)
        if tipo == "IR":                        # planificador de tramo
            self.dock = arg
            xd, yd = self.docks[arg]
            phi = norm(math.atan2(yd - self.y, xd - self.x) - self.th)
            L = math.hypot(xd - self.x, yd - self.y)
            self.giro_tramo = phi
            self.plan[:0] = [("GIRA", phi), ("AVANZA", arg), ("PARADA", arg)]
            return self._siguiente()
        if tipo == "APUNTA":                    # girar hacia el dock desde donde esta
            xd, yd = self.docks[arg]
            tipo, arg = "GIRA", norm(math.atan2(yd - self.y, xd - self.x) - self.th)
        elif tipo == "ORIENTA":                 # quedar con el rumbo de llegada al dock
            tipo, arg = "GIRA", norm(arg - self.th)
        self.estado, self.t_est = tipo, 0.0
        if tipo == "RETROCEDE":
            self.s0, self.rumbo, self.obj = self.s_prev, self.th, arg
        elif tipo == "GIRA":
            self.th0, self.obj, self.t_tol = self.th, arg, 0.0
        elif tipo == "PARADA":
            self.par_n, self.par_sum = 0, 0.0
            self.lecturas = []
            if not self.en_pit:                 # el robot frena en el dock: empieza el pit
                self.en_pit, self.t_freno, self.pit_reg = True, self.t, None
        elif tipo == "AVANZA":
            if self.modo == "recta":            # arg = largo (m)
                L, self.rumbo = arg, self.th
            else:                               # arg = dock: se re-planea desde la pose tras el giro
                xd, yd = self.docks[arg]
                L = math.hypot(xd - self.x, yd - self.y)
                self.rumbo = math.atan2(yd - self.y, xd - self.x)
                self.L_tramo = L                # para estimar cuanto se torcio al llegar
            self.rumbo += math.atan2(self.desvio, 2.0)  # desvio medido en tramos de 2 m: angulo fijo
            self.s0 = self.s_prev
            self.obj = max(0.0, L - self.freno)

    def update(self, dt):
        self.t += dt
        self.t_est += dt
        v = w = 0.0
        if self.estado == "SESGO":
            if self.t_est >= self.t_sesgo and self.s_prev is not None:
                self.sesgo = self.sesgo_sum / max(1, self.sesgo_n)
                if self.estacion and self.modo == "cuadrado":   # largada: E1 carga la pieza A antes de salir
                    self.dock, self.inicial = 0, True
                    self.en_pit, self.t_freno, self.pit_reg = True, self.t, None
                    self._fin_pit()
                else:
                    self._siguiente()
        elif self.estado == "GIRA":
            e = self.obj - (self.th - self.th0)
            ep = e - self.w_ahora * self.t_pred         # error que habra cuando el robot reaccione
            w = clamp(self.kp_giro * ep, -self.w_max, self.w_max)
            if abs(e) < self.tol and abs(self.w_ahora) < 0.05:
                w = 0.0                             # dentro de la tolerancia y quieto
            elif abs(w) < self.w_min:
                w = math.copysign(self.w_min, ep)   # minimo para vencer el roce (arranca con ~0.31)
            self.t_tol = self.t_tol + dt if abs(e) < self.tol else 0.0
            if self.t_tol >= 0.2 or self.t_est > 15.0:
                w = 0.0
                # el derrape al girar corre el centro hacia afuera del giro (a la derecha si giro a la izquierda)
                frac = (self.th - self.th0) / (math.pi / 2)   # +1 en un giro de 90 grados a la izquierda
                self.x += frac * self.r_giro * math.sin(self.th)
                self.y -= frac * self.r_giro * math.cos(self.th)
                self._siguiente()
        elif self.estado == "AVANZA":
            v = self.v
            w = clamp(self.kp_rumbo * norm(self.rumbo - self.th), -self.w_max, self.w_max)
            if self.cd * (self.s_prev - self.s0) >= self.obj or self.t_est > 60.0:
                v = w = 0.0
                self._siguiente()
        elif self.estado == "RETROCEDE":
            v = -self.v
            w = clamp(self.kp_rumbo * norm(self.rumbo - self.th), -self.w_max, self.w_max)
            if self.cd * (self.s0 - self.s_prev) >= max(0.0, self.obj - self.freno) or self.t_est > 20.0:
                v = w = 0.0
                self._siguiente()
        elif self.estado == "PARADA":
            if self.t_est >= (self.t_par_reint if self.reint else self.t_parada):   # ya quieto: llegada creida
                self.llegadas.append((self.dock, self.x, self.y, self.th))
                if self.par_n > 25:                 # >= 1 s de muestras quietas
                    self.sesgo = self.par_sum / self.par_n
                if self.usar_tag and len(self.lecturas) >= 5:
                    self._reset_con_tag()           # reset de pose con la camara
                    _, _, ex, ey, eth = self.pits[-1]
                    if self.pit_reg is None:        # error de llegada (antes del acople) y error de la pose creida
                        self.pit_reg = [math.hypot(ex, ey), eth, self.err_creencia]
                    fuera = math.hypot(ex, ey) > self.tol_pos or abs(eth) > self.tol_ang
                    if fuera and self.reint < self.max_reint:   # acople fino: retrocede, apunta, avanza, orienta
                        self.reint += 1
                        self.reint_pit += 1
                        self.acoples.append((self.dock, self.reint, math.hypot(ex, ey) * 100, math.degrees(eth)))
                        psi = round(self.th / (math.pi / 2)) * (math.pi / 2)
                        self.plan[:0] = [("RETROCEDE", self.retro), ("APUNTA", self.dock),
                                         ("AVANZA", self.dock), ("ORIENTA", psi), ("PARADA", self.dock)]
                        self._siguiente()
                        return v, w
                    self.reint = 0
                elif self.reset_manual:             # una persona lo puso sobre la cruz
                    self.x, self.y = self.docks[self.dock]
                    self.th = round(self.th / (math.pi / 2)) * (math.pi / 2)
                    self.pits.append((self.dock, 0, 0.0, 0.0, 0.0))
                else:
                    self.pits.append((self.dock, 0, None, None, None))
                self._fin_pit()
        elif self.estado == "ESTACION":           # quieto hasta que la estacion cambie la pieza
            if self.respuesta is True:
                self.eventos.append(("pit_ok", self.dock + 1))
                self._salir_pit()
            elif self.respuesta is False and self.rech < self.max_rech:
                self.rech += 1                      # rechazo: no es intervencion, se vuelve a pedir
                self.eventos.append(("reintento", self.dock + 1))
                self._fin_pit()
            elif self.respuesta is False or self.t_est > self.t_estacion:
                self.eventos.append(("sin_respuesta", self.dock + 1))
                self._salir_pit()
        return v, w

    def _fin_pit(self):
        """Acople terminado. Con carrera: pedir el cambio de pieza a la estacion y esperar."""
        if not self.estacion:
            return self._salir_pit()
        xd, yd = self.docks[self.dock]
        psi = round(self.th / (math.pi / 2)) * (math.pi / 2)
        dx, dy = self.x - xd, self.y - yd           # pose respecto al dock, en el marco del robot llegando
        self.pedido = (self.dock + 1, math.cos(psi) * dx + math.sin(psi) * dy,
                       -math.sin(psi) * dx + math.cos(psi) * dy, math.degrees(norm(self.th - psi)))
        self.respuesta, self.estado, self.t_est = None, "ESTACION", 0.0

    def _salir_pit(self):
        k, n, ex, ey, eth = self.pits[-1] if self.pits else (None, 0, None, None, None)
        antes = self.pit_reg or [None, None, None]
        despues = [math.hypot(ex, ey), eth] if (k == self.dock and ex is not None) else [None, None]
        self.pits_reg.append(dict(vuelta=len(self.vueltas) + 1, estacion=self.dock + 1, t_llegada=self.t_freno,
                                  t_pit=self.t - self.t_freno, err_antes=antes[0], ang_antes=antes[1],
                                  err_despues=despues[0], ang_despues=despues[1], reintentos=self.reint_pit,
                                  err_odom=antes[2],
                                  cd=self.cd, ca=self.ca))
        self.en_pit, self.pit_reg, self.reint_pit = False, None, 0
        self.rech = 0
        if self.modo == "cuadrado" and self.dock == 0 and not self.inicial:
            self.vueltas.append(len(self.vueltas) + 1)  # el pit en E1 cierra la vuelta
        self.inicial = False
        self._siguiente()


class Enlace:
    """Conexion MQTT con la carrera (contrato del curso, docs/arquitectura/00-contrato-mqtt.md). Sin ROS.

    Lee:      granprix/carrera/estado (fase, equipos), granprix/carrera/bandera, granprix/eqNN/turno,
              granprix/estacion/+/resultado
    Publica:  granprix/estacion/N/solicitud, granprix/eqNN/evento, /vuelta, /telemetria
    El robot solo se mueve si hay enlace con el broker, la fase es "carrera", el equipo esta en la
    tanda y no hay bandera roja (vigilante: sin broker el robot se queda quieto).
    """

    def __init__(self, host, puerto, equipo, usuario=None, clave=None):
        import paho.mqtt.client as mqtt
        self.equipo, self.base = equipo, f"granprix/eq{equipo:02d}"
        self.fase, self.equipos, self.bandera, self.autorizado = None, [], "verde", True
        self.resultados = {}                    # estacion -> ok (el ultimo que llego para este equipo)
        self.cli = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=f"carrito{equipo:02d}")
        if usuario:
            self.cli.username_pw_set(usuario, clave)
        self.cli.on_connect = self._conectado
        self.cli.on_message = self._mensaje
        self.cli.reconnect_delay_set(1, 2)
        self.cli.connect_async(host, puerto, keepalive=1)   # ping cada 1 s: se nota rapido si el broker cae
        self.cli.loop_start()

    def _conectado(self, cli, ud, flags, rc, props=None):
        for t in ("granprix/carrera/estado", "granprix/carrera/bandera", f"{self.base}/turno",
                  "granprix/estacion/+/resultado"):
            cli.subscribe(t, qos=1)

    def _mensaje(self, cli, ud, m):
        import json
        try:
            d = json.loads(m.payload)
        except ValueError:
            return
        if m.topic == "granprix/carrera/estado":
            self.fase, self.equipos = d.get("fase"), d.get("equipos", [])
        elif m.topic == "granprix/carrera/bandera":
            self.bandera = d.get("bandera", "verde")
        elif m.topic == f"{self.base}/turno":
            self.autorizado = bool(d.get("autorizado", False))
        elif m.topic.endswith("/resultado") and d.get("equipo") == self.equipo:
            self.resultados[int(m.topic.split("/")[2])] = bool(d.get("ok"))

    def conectado(self):
        return self.cli.is_connected()

    def motivo_quieto(self):
        """None si puede moverse; si no, el motivo."""
        if not self.conectado():
            return "sin enlace con el broker"
        if self.bandera == "roja" or self.fase == "roja":
            return "bandera roja"
        if self.fase != "carrera" or self.equipo not in self.equipos or not self.autorizado:
            return f"esperando la largada (fase={self.fase})"
        return None

    def _pub(self, topico, qos=1, **campos):
        import json
        import time
        self.cli.publish(topico, json.dumps({"v": 1, "ts": time.time(), "equipo": self.equipo, **campos}), qos=qos)

    def solicitud(self, estacion, dx, dy, dth):
        self.resultados.pop(estacion, None)
        self._pub(f"granprix/estacion/{estacion}/solicitud", dock=estacion,
                  pose={"dx": round(dx, 4), "dy": round(dy, 4), "dth": round(dth, 2)})

    def tomar_resultado(self, estacion):
        return self.resultados.pop(estacion, None)

    def evento(self, tipo, estacion):
        self._pub(f"{self.base}/evento", tipo=tipo, estacion=estacion)

    def vuelta(self, numero, t_inicio, t_fin):
        self._pub(f"{self.base}/vuelta", numero=numero, t_inicio=t_inicio, t_fin=t_fin, estaciones=[2, 3, 4, 1])

    def telemetria(self, x, y, th_deg, v):
        self._pub(f"{self.base}/telemetria", qos=0, pose={"x": round(x, 3), "y": round(y, 3),
                  "th": round(th_deg, 1)}, velocidad=round(v, 3))


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu
    from geometry_msgs.msg import Twist, PoseStamped

    class Ejecutor(Node):
        def __init__(self):
            super().__init__("ejecutor")
            d = Core()
            self.declare_parameters("", [
                ("modo", "cuadrado"), ("vueltas", 1), ("lado", 2.0), ("linear_speed", d.v), ("max_angular", d.w_max),
                ("cd", d.cd), ("ca", d.ca), ("freno", d.freno), ("t_parada", d.t_parada),
                ("reset_manual", False), ("r_giro", d.r_giro), ("desvio", d.desvio),
                ("usar_tag", True), ("cam_off", d.cam_off), ("tag_dist", d.tag_dist), ("ref_tags", [0.0]),
                ("reintentos", d.max_reint), ("tol_coh", math.degrees(d.tol_coh)),
                ("w_min", d.w_min), ("tol_giro", math.degrees(d.tol)), ("t_pred", d.t_pred),
                ("mqtt", False), ("broker", "localhost"), ("puerto", 1883), ("equipo", 8),
                ("t_estacion", d.t_estacion), ("alfa", d.alfa), ("retro", d.retro),
                ("t_par_reint", d.t_par_reint), ("alfa_ca", d.alfa_ca),
                ("destino", 1), ("tramos", 1), ("tol_pos", d.tol_pos), ("log_csv", "")])
            g = lambda n: self.get_parameter(n).value
            self.c = Core(modo=g("modo"), vueltas=int(g("vueltas")), lado=float(g("lado")), destino=int(g("destino")), tramos=int(g("tramos")),
                          v=float(g("linear_speed")),
                          w_max=float(g("max_angular")), cd=float(g("cd")), ca=float(g("ca")),
                          freno=float(g("freno")), t_parada=float(g("t_parada")),
                          reset_manual=bool(g("reset_manual")), r_giro=float(g("r_giro")),
                          desvio=float(g("desvio")), usar_tag=bool(g("usar_tag")),
                          cam_off=float(g("cam_off")), tag_dist=float(g("tag_dist")),
                          ref_tags=[float(v) for v in g("ref_tags")] if len(g("ref_tags")) >= 3 else None,
                          reintentos=int(g("reintentos")), tol_coh=math.radians(float(g("tol_coh"))),
                          w_min=float(g("w_min")), tol_giro=math.radians(float(g("tol_giro"))),
                          t_pred=float(g("t_pred")), estacion=bool(g("mqtt")),
                          t_estacion=float(g("t_estacion")), alfa=float(g("alfa")),
                          retro=float(g("retro")), t_par_reint=float(g("t_par_reint")),
                          alfa_ca=float(g("alfa_ca")), tol_pos=float(g("tol_pos")))
            self.enlace = None
            if g("mqtt"):                       # carrera: espera la largada y pide el pit a la estacion
                import os
                eq = int(g("equipo"))
                self.enlace = Enlace(g("broker"), int(g("puerto")), eq, usuario=f"carrito{eq:02d}",
                                     clave=os.environ.get("GRANPRIX_MQTT_CLAVE"))
            self.quieto_dicho = None
            self.n_loop = 0
            self.eventos_dichos = 0
            self.vueltas_dichas = 0
            self.t_vuelta = None
            self.s = 0.0
            self.xy = None
            self.t_imu = None
            self.wz = 0.0
            self.rx = {"odom": None, "imu": None}
            self.log = None
            if g("log_csv"):
                self.f = open(g("log_csv"), "w", newline="")
                self.log = csv.writer(self.f)
                self.log.writerow(["t", "estado", "x", "y", "th_deg", "s_odom", "v", "w", "wz"])
                self.fp = open(g("log_csv").replace(".csv", "") + "_pits.csv", "w", newline="")
                self.pits_csv = csv.writer(self.fp)
                self.pits_csv.writerow(["vuelta", "estacion", "t_llegada", "t_pit", "err_antes_cm", "ang_antes_deg",
                                        "err_despues_cm", "ang_despues_deg", "reintentos", "cd", "ca",
                                        "err_odometria_cm"])
            self.cals_dichas = 0
            self.pitsreg_dichos = 0
            self.create_subscription(Odometry, "/odom", self.on_odom, 10)
            self.create_subscription(Imu, "/imu", self.on_imu, 50)
            self.create_subscription(PoseStamped, "/tag/pose", self.on_tag, 10)
            self.pits_dichos = 0
            self.acoples_dichos = 0
            self.dudas_dichas = 0
            self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
            self.create_timer(1.0 / 30.0, self.loop)
            self.reportado = 0
            self.fin_dicho = False
            self.get_logger().info(f"ejecutor listo: modo={g('modo')} cd={self.c.cd} ca={self.c.ca} "
                                   f"freno={self.c.freno} r_giro={self.c.r_giro} desvio={self.c.desvio} "
                                   f"tags con referencia={sorted(self.c.ref)}. Quieto 2 s para medir el sesgo del giroscopio...")

        def now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def on_odom(self, m):
            p, q = m.pose.pose.position, m.pose.pose.orientation
            yaw_o = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            if self.xy is not None:            # avance con signo: el vaiven al girar se cancela
                dx, dy = p.x - self.xy[0], p.y - self.xy[1]
                self.s += dx * math.cos(yaw_o) + dy * math.sin(yaw_o)
            self.xy = (p.x, p.y)
            self.c.odom(self.s)
            self.rx["odom"] = self.now()

        def on_tag(self, m):
            try:
                ident = int(m.header.frame_id.replace("tag", ""))
            except ValueError:
                return
            q = m.pose.orientation
            self.c.tag(ident, m.pose.position.x, m.pose.position.y, 2 * math.atan2(q.z, q.w))

        def on_imu(self, m):
            t = self.now()
            self.wz = m.angular_velocity.z
            if self.t_imu is not None:
                self.c.imu(self.wz, t - self.t_imu)
            self.t_imu = t
            self.rx["imu"] = t

        def carrera(self, v):
            """Solicitudes, resultados, eventos, vueltas y telemetria por MQTT."""
            c, e = self.c, self.enlace
            if c.pedido:
                est, dx, dy, dth = c.pedido
                e.solicitud(est, dx, dy, dth)
                self.get_logger().info(f"SOLICITUD estacion {est}: dx {dx * 100:+.1f} cm  dy {dy * 100:+.1f} cm  "
                                       f"dth {dth:+.1f} deg -> esperando el cambio de pieza")
                c.pedido = None
            if c.estado == "ESTACION" and c.respuesta is None:
                r = e.tomar_resultado(c.dock + 1)
                if r is not None:
                    self.get_logger().info(f"RESULTADO estacion {c.dock + 1}: {'ok' if r else 'rechazo'}")
                    c.respuesta = r
            while self.eventos_dichos < len(c.eventos):
                tipo, est = c.eventos[self.eventos_dichos]
                if tipo == "sin_respuesta":
                    self.get_logger().info(f"PIT estacion {est}: sin respuesta valida, sigue")
                else:
                    e.evento(tipo, est)
                self.eventos_dichos += 1
            while self.vueltas_dichas < len(c.vueltas):
                ahora = time.time()
                e.vuelta(c.vueltas[self.vueltas_dichas], self.t_vuelta, ahora)
                self.get_logger().info(f"VUELTA {c.vueltas[self.vueltas_dichas]} cerrada: {ahora - self.t_vuelta:.1f} s")
                self.t_vuelta = ahora
                self.vueltas_dichas += 1
            self.n_loop += 1
            if self.n_loop % 6 == 0:                # 5 Hz
                e.telemetria(c.x, c.y, math.degrees(c.th), v)

        def loop(self):
            t = self.now()
            cmd = Twist()
            vivos = all(r is not None and t - r < 0.5 for r in self.rx.values())
            quieto = self.enlace.motivo_quieto() if self.enlace else None
            if quieto != self.quieto_dicho and self.c.estado != "FIN":
                self.get_logger().info(f"DETENIDO: {quieto}" if quieto else "EN MARCHA")
                self.quieto_dicho = quieto
            if vivos and quieto is None and self.c.estado != "FIN":
                if self.t_vuelta is None:
                    self.t_vuelta = time.time()     # largada: empieza la vuelta 1
                v, w = self.c.update(1.0 / 30.0)
                cmd.linear.x, cmd.angular.z = float(v), float(w)
            self.pub.publish(cmd)
            if self.enlace:
                self.carrera(cmd.linear.x)
            if self.log:
                c = self.c
                self.log.writerow([f"{c.t:.3f}", c.estado, f"{c.x:.4f}", f"{c.y:.4f}",
                                   f"{math.degrees(c.th):.2f}", f"{self.s:.4f}",
                                   f"{cmd.linear.x:.3f}", f"{cmd.angular.z:.3f}", f"{self.wz:.4f}"])
            while self.reportado < len(self.c.llegadas):
                k, x, y, th = self.c.llegadas[self.reportado]
                self.get_logger().info(f"LLEGADA E{k + 1}: cree x={x * 100:.1f} cm  y={y * 100:.1f} cm  "
                                       f"th={math.degrees(th):.1f} deg")
                self.reportado += 1
            while self.acoples_dichos < len(self.c.acoples):
                k, n, e, a = self.c.acoples[self.acoples_dichos]
                self.get_logger().info(f"ACOPLE E{k + 1}: fuera de tolerancia ({e:.1f} cm, {a:+.1f} deg) -> reintento {n}")
                self.acoples_dichos += 1
            while self.dudas_dichas < len(self.c.dudas):
                k, a, d = self.c.dudas[self.dudas_dichas]
                self.get_logger().info(f"PIT E{k + 1}: giro del tag dudoso ({a:+.1f} deg, difiere {d:+.1f} deg del "
                                       f"giroscopio) -> rumbo solo con giroscopio")
                self.dudas_dichas += 1
            while self.cals_dichas < len(self.c.cals):
                k, cd, ca, cdm, cam = self.c.cals[self.cals_dichas]
                self.get_logger().info(f"CALIBRACION E{k + 1}: cd {cd:.4f} (medido {cdm:.4f})  ca {ca:.4f} (medido {cam:.4f})")
                self.cals_dichas += 1
            while self.pitsreg_dichos < len(self.c.pits_reg):
                r = self.c.pits_reg[self.pitsreg_dichos]
                f = lambda v, k=1.0, d=1: "" if v is None else f"{v * k:.{d}f}"
                if self.log:
                    self.pits_csv.writerow([r["vuelta"], r["estacion"], f"{r['t_llegada']:.1f}", f"{r['t_pit']:.1f}",
                                            f(r["err_antes"], 100), f(r["ang_antes"], 57.29578),
                                            f(r["err_despues"], 100), f(r["ang_despues"], 57.29578),
                                            r["reintentos"], f"{r['cd']:.4f}", f"{r['ca']:.4f}", f(r["err_odom"], 100)])
                    self.fp.flush()
                self.get_logger().info(f"PIT E{r['estacion']} terminado: {r['t_pit']:.1f} s, error {f(r['err_antes'], 100)} -> "
                                       f"{f(r['err_despues'], 100)} cm, reintentos {r['reintentos']}")
                self.pitsreg_dichos += 1
            while self.pits_dichos < len(self.c.pits):
                k, n, dx, dy, dth = self.c.pits[self.pits_dichos]
                if dx is None:
                    self.get_logger().info(f"PIT E{k + 1}: sin tag (sigue con la pose creida)")
                elif n == 0:
                    self.get_logger().info(f"PIT E{k + 1}: reset manual")
                else:
                    self.get_logger().info(f"PIT E{k + 1}: tag {n} lecturas -> dx {dx * 100:+.1f} cm  "
                                           f"dy {dy * 100:+.1f} cm  dth {math.degrees(dth):+.1f} deg")
                self.pits_dichos += 1
            if self.c.estado == "FIN" and not self.fin_dicho:
                self.get_logger().info(f"FIN. giro acumulado (giroscopio) = {math.degrees(self.c.th):.1f} deg, "
                                       f"avance /odom = {self.s * 100:.1f} cm, t = {self.c.t:.1f} s")
                self.fin_dicho = True

    rclpy.init(args=args)
    node = Ejecutor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.pub.publish(Twist())
        except Exception:
            pass
        if node.log:
            node.f.close()
            node.fp.close()


if __name__ == "__main__":
    main()
