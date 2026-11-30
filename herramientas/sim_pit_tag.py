"""Simula 2 vueltas sin tocar el robot: giros con ruido y deriva lateral; en cada parada el tag mide la pose real."""
import sys, math
import numpy as np
sys.path.insert(0, str(__import__("pathlib").Path(__file__).resolve().parents[1] / "carrito"))
from ejecutor import Core
def corre(usar_tag, ruido_giro_deg=2.0, lat=0.055, crab=0.0175, semilla=3, ruido_tag=(0.005, 1.0)):
    rng = np.random.default_rng(semilla)
    c = Core(modo="cuadrado", vueltas=2, t_parada=3.0, usar_tag=usar_tag)
    x = y = th = 0.0; s = 0.0; va = wa = 0.0; dt = 1/30; tau = 0.27; prev = c.estado; real = []; extra = 1.0; th_g = 0.0
    for _ in range(int(600/dt)):
        v, w = c.update(dt)
        if c.estado == "GIRA" and prev != "GIRA":
            th_g = th; extra = 1 + rng.normal(0, math.radians(ruido_giro_deg)/(math.pi/2))
        if prev == "GIRA" and c.estado != "GIRA":
            fr = (th - th_g)/(math.pi/2); x += fr*lat*math.sin(th); y -= fr*lat*math.cos(th)
        if prev == "PARADA" and c.estado != "PARADA":
            pass
        if c.estado == "PARADA" and abs(c.t_est - 2.9) < dt/2:
            real.append((x, y, th))                   # pose real ya quieta, antes de que el robot la corrija
        if c.estado == "PARADA" and c.t_est > 0.5:   # el tag ve la pose real (con ruido)
            k = c.dock; xd, yd = c.docks[k]; psi = round(th/(math.pi/2))*(math.pi/2)
            ex, ey = x - xd, y - yd
            rx = math.cos(psi)*ex + math.sin(psi)*ey; ry = -math.sin(psi)*ex + math.cos(psi)*ey; dth = th - psi
            xcam = rx + c.cam_off*math.cos(dth); ycam = ry + c.cam_off*math.sin(dth)
            c.tag(k + 1, c.tag_dist - xcam + rng.normal(0, ruido_tag[0]), -ycam + rng.normal(0, ruido_tag[0]),
                  -dth + math.radians(rng.normal(0, ruido_tag[1])))
        prev = c.estado
        va += (v - va)*dt/tau; wa += (w - wa)*dt/tau
        wr = wa*extra
        rx_, ry_ = math.sin(th), -math.cos(th)
        x += va*1.005*math.cos(th)*dt + crab*va*rx_*dt; y += va*1.005*math.sin(th)*dt + crab*va*ry_*dt
        th += wr*dt; s += va*dt
        c.imu(wa/1.03 + 0.0076, dt); c.odom(s)       # el giroscopio no ve el derrape extra
        if c.estado == "FIN": break
    errs = [round(math.hypot(xr - c.docks[k][0], yr - c.docks[k][1])*100, 1) for (k, *_), (xr, yr, _) in zip(c.llegadas, real)]
    return errs
for sem in (1, 2, 3):
    print("semilla", sem, "sin tag:", corre(False, semilla=sem), "\n          con tag:", corre(True, semilla=sem))
