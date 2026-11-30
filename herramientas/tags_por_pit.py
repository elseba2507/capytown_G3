import math, sys, csv, numpy as np
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore
from pathlib import Path
ts = get_typestore(Stores.ROS2_HUMBLE)
bag, csvf = sys.argv[1], sys.argv[2]
tags=[]; cmd=[]
with AnyReader([Path(bag)], default_typestore=ts) as r:
    for c,t,raw in r.messages(connections=[c for c in r.connections if c.topic in ('/tag/pose','/cmd_vel')]):
        m=r.deserialize(raw,c.msgtype)
        if c.topic=='/cmd_vel': cmd.append((t*1e-9, m.linear.x, m.angular.z))
        else:
            q=m.pose.orientation
            tags.append((t*1e-9, m.header.frame_id, m.pose.position.x*100, m.pose.position.y*100, math.degrees(2*math.atan2(q.z,q.w))))
t_first = next(t for t,v,w in cmd if abs(v)>1e-6 or abs(w)>1e-6)
rows=list(csv.DictReader(open(csvf)))
c_first = next(float(r['t']) for r in rows if abs(float(r['v']))>1e-6 or abs(float(r['w']))>1e-6)
off = t_first - c_first
# PARADA windows
win=[]; prev=None
for r in rows:
    if r['estado']!=prev:
        if prev=='PARADA': win[-1][1]=float(r['t'])
        if r['estado']=='PARADA': win.append([float(r['t']), None, float(r['th_deg'])])
        prev=r['estado']
for a,b,th in win:
    sel=[x for x in tags if a+off+0.5 < x[0] < (b or 1e9)+off]
    if not sel: print("pit", a, "sin tags"); continue
    A=np.array([x[2:] for x in sel])
    print(f"PIT t={a:.1f} th_gyro={th:.1f} {sel[0][1]} n={len(sel)} med {np.median(A,0).round(1)} std {A.std(0).round(1)}")
    if len(sys.argv)>3:
        for x in sel: print(f"    {x[2]:6.1f} {x[3]:6.1f} {x[4]:6.1f}")
