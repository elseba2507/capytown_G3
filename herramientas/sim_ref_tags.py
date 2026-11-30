"""2 vueltas sin tocar el robot con tags torcidos/corridos: sin referencia vs con ref_tags medida en cada cruz."""
import sys, math
import numpy as np
sys.path.insert(0, str(__import__("pathlib").Path(__file__).resolve().parents[1] / "carrito"))
from ejecutor import Core
CAM = 0.12
# tag k: (corrimiento lateral m, distancia extra m, giro del tag deg) respecto a lo ideal
TAGS = {1: (0.01, 0.02, -1.9), 2: (-0.015, -0.01, 3.9), 3: (0.02, 0.015, -4.5), 4: (0.0, -0.02, 5.0)}
def lectura(k, x, y, th, docks):
    psi = [3*math.pi/2, 0, math.pi/2, math.pi][k - 1]          # rumbo de llegada a E1..E4
    xd, yd = docks[k - 1]; ul, ud, b = TAGS[k]; b = math.radians(b)
    fx, fy = math.cos(psi), math.sin(psi); rx, ry = math.sin(psi), -math.cos(psi)
    T = (xd + (0.28 + CAM + ud)*fx + ul*rx, yd + (0.28 + CAM + ud)*fy + ul*ry)
    n = (-(fx*math.cos(b) - fy*math.sin(b)), -(fx*math.sin(b) + fy*math.cos(b)))   # normal del tag, girada b
    r = (-n[1], n[0]) if False else (n[1]*-1*-1, -n[0]*-1*-1)                     # derecha vista desde la camara
    r = (-n[1], n[0]); r = (r[0], r[1]) if (r[0]*rx + r[1]*ry) > 0 else (-r[0], -r[1])
    C = (x + CAM*math.cos(th), y + CAM*math.sin(th)); F = (math.cos(th), math.sin(th))
    v = (C[0] - T[0], C[1] - T[1])
    return v[0]*n[0] + v[1]*n[1], v[0]*r[0] + v[1]*r[1], math.atan2(F[0]*r[0] + F[1]*r[1], -(F[0]*n[0] + F[1]*n[1]))
def corre(con_ref, sem=1):
    rng = np.random.default_rng(sem)
    docks = [(0, 0), (2, 0), (2, 2), (0, 2)]
    ref = []
    for k in (1, 2, 3, 4):                                       # robot puesto perfecto en cada cruz
        psi = [3*math.pi/2, 0, math.pi/2, math.pi][k - 1]
        d, l, g = lectura(k, *docks[k - 1], psi, docks); ref += [d*100, l*100, math.degrees(g)]
    c = Core(modo="cuadrado", vueltas=2, t_parada=3.0, r_giro=0.0, desvio=0.0, ref_tags=ref if con_ref else None)   # planta sin corrimiento lateral
    x = y = th = 0.0; s = 0.0; va = wa = 0.0; dt = 1/30; tau = 0.27; prev = c.estado; real = []; extra = 1.0
    for _ in range(int(600/dt)):
        v, w = c.update(dt)
        if c.estado == "GIRA" and prev != "GIRA": extra = 1 + rng.normal(0, math.radians(1.5)/(math.pi/2))
        if c.estado == "PARADA" and abs(c.t_est - 2.9) < dt/2: real.append((x, y))
        if c.estado == "PARADA" and c.t_est > 0.5:
            d, l, g = lectura(c.dock + 1, x, y, th, docks)
            c.tag(c.dock + 1, d + rng.normal(0, .004), l + rng.normal(0, .004), g + math.radians(rng.normal(0, 1)))
        prev = c.estado
        va += (v - va)*dt/tau; wa += (w - wa)*dt/tau; wr = wa*extra
        x += va*math.cos(th)*dt; y += va*math.sin(th)*dt; th += wr*dt; s += va*dt
        c.imu(wa/1.03 + 0.0076, dt); c.odom(s)
        if c.estado == "FIN": break
    return [round(math.hypot(xr - c.docks[k][0], yr - c.docks[k][1])*100, 1) for (k, *_), (xr, yr) in zip(c.llegadas, real)]
if __name__ == "__main__":
  for sem in (1, 2):
      print("sem", sem, "sin referencia:", corre(False, sem), "\n       con ref_tags  :", corre(True, sem))
