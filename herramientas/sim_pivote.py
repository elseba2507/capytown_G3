"""Simula el cuadrado con reset manual y una planta que gira sobre un punto adelantado y deriva de lado."""
import sys, math
sys.path.insert(0, str(__import__("pathlib").Path(__file__).resolve().parents[1] / "carrito"))
from ejecutor import Core
def corre(r_planta, r_giro, crab=0.0, desvio=0.0, reset=True, lat=0.0):
    c = Core(modo="cuadrado", vueltas=1, t_parada=6.0, reset_manual=reset, r_giro=r_giro, desvio=desvio)
    th_g=0.0; x=y=th=0.0; s=0.0; va=wa=0.0; dt=1/30; tau=0.27; prev=c.estado; real=[]
    for _ in range(int(400/dt)):
        v,w=c.update(dt)
        if prev=="PARADA" and c.estado!="PARADA":
            real.append((x,y,th))
            if reset:
                k=c.llegadas[-1][0]; x,y=c.docks[k]; th=round(th/(math.pi/2))*(math.pi/2)
        if prev=="GIRA" and c.estado!="GIRA" and lat:     # al terminar el giro el centro queda corrido de lado
            fr=(th-th_g)/(math.pi/2); x+=fr*lat*math.sin(th); y-=fr*lat*math.cos(th)
        if c.estado=="GIRA" and prev!="GIRA": th_g=th
        prev=c.estado
        va+=(v-va)*dt/tau; wa+=(w-wa)*dt/tau
        rx,ry=math.sin(th),-math.cos(th)
        x+=va*1.005*math.cos(th)*dt + r_planta*wa*rx*dt + crab*va*rx*dt
        y+=va*1.005*math.sin(th)*dt + r_planta*wa*ry*dt + crab*va*ry*dt
        th+=wa*dt; s+=va*dt
        c.imu(wa/1.03+0.0076, dt); c.odom(s)
        if c.estado=="FIN": break
    out=[]
    for (k,_,_,_),(xr,yr,thr) in zip(c.llegadas, real):
        xd,yd=c.docks[k]; ex,ey=xr-xd,yr-yd
        lat=math.sin(thr)*ex-math.cos(thr)*ey; lon=math.cos(thr)*ex+math.sin(thr)*ey
        out.append(f"{lat*100:+.1f}/{lon*100:+.1f}")
    return out
print("(lateral a la derecha / longitudinal) en cm, por llegada E2 E3 E4 E1")
print(" planta ideal                         :", corre(0, 0.0))
print(" corrim. 5.5 cm al girar + deriva 1.75%:", corre(0, 0.0, crab=0.0175, lat=0.055))
print(" ... con r_giro 0.05 desvio 0.035      :", corre(0, 0.05, crab=0.0175, lat=0.055, desvio=0.035))
