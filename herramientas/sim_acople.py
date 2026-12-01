"""2 vueltas sin tocar: tags torcidos con referencia, ruido de giro; error final en cada dock con y sin acople fino."""
import sys, math, pathlib
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import numpy as np
sys.path.insert(0, str(__import__("pathlib").Path(__file__).resolve().parents[1] / "carrito"))
from sim_ref_tags import lectura
from ejecutor import Core
def corre(reint, sem, ruido_deg=1.5):
    rng = np.random.default_rng(sem); docks = [(0, 0), (2, 0), (2, 2), (0, 2)]; ref = []
    for k in (1, 2, 3, 4):
        psi = [3*math.pi/2, 0, math.pi/2, math.pi][k - 1]; d, l, g = lectura(k, *docks[k - 1], psi, docks); ref += [d*100, l*100, math.degrees(g)]
    c = Core(modo="cuadrado", vueltas=2, t_parada=3.0, r_giro=0.0, desvio=0.0, ref_tags=ref, reintentos=reint)
    x = y = th = 0.0; s = 0.0; va = wa = 0.0; dt = 1/30; tau = 0.27; prev = c.estado; extra = 1.0; finales = []; t = 0
    for _ in range(int(900/dt)):
        v, w = c.update(dt); t += dt
        if c.estado == "GIRA" and prev != "GIRA": extra = 1 + rng.normal(0, math.radians(ruido_deg)/(math.pi/2))
        if c.estado == "PARADA" and abs(c.t_est - 1.4) < dt/2: ultimo = (c.dock, x, y)
        if prev == "PARADA" and c.estado not in ("PARADA", "RETROCEDE"):
            k, xr, yr = ultimo; finales.append(round(math.hypot(xr - docks[k][0], yr - docks[k][1])*100, 1))
        if c.estado == "PARADA" and c.t_est > 0.5:
            d, l, g = lectura(c.dock + 1, x, y, th, docks)
            c.tag(c.dock + 1, d + rng.normal(0, .004), l + rng.normal(0, .004), g + math.radians(rng.normal(0, 1)))
        prev = c.estado
        va += (v - va)*dt/tau; wa += (w - wa)*dt/tau; wr = wa*extra
        x += va*math.cos(th)*dt; y += va*math.sin(th)*dt; th += wr*dt; s += va*dt
        c.imu(wa/1.03 + 0.0076, dt); c.odom(s)
        if c.estado == "FIN": break
    return finales, len(c.acoples), round(t)
for sem in (1, 2, 3):
    for r in (0, 2):
        f, n, t = corre(r, sem)
        print(f"sem {sem} reintentos {r}: error final por dock {f}  reintentos usados {n}  dentro de 4 cm {sum(e <= 4 for e in f)}/{len(f)}  t {t}s")
