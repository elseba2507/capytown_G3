#!/usr/bin/env python3
"""GranPrix capytown_G3 · Percepcion: prueba de camara y AprilTag 36h11 (sin ROS).

Abre la camara con OpenCV, busca tags 36h11 y, si conoce fx, calcula donde esta la camara
respecto al tag con solvePnP. Guarda la ultima imagen con los tags marcados en prueba_tag.jpg.

    python3 prueba_tag.py                       # solo detecta: id, lado en pixeles
    python3 prueba_tag.py --dist 0.28           # calibra fx con el tag a 28 cm, de frente y centrado
    python3 prueba_tag.py --fx 610              # pose: distancia, lateral y giro respecto al tag

Convenios (mirando el tag desde el carrito):
    dist  = distancia de la camara al plano del tag (m)
    lat   = + si la camara esta a la DERECHA del centro del tag (m)
    giro  = + si la camara apunta a la DERECHA del tag (grados)
"""
import argparse
import math
import time

import cv2
import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("--dev", type=int, default=0, help="numero de /dev/videoN")
ap.add_argument("--tam", type=float, default=0.06, help="lado del cuadrado negro (m)")
ap.add_argument("--fx", type=float, default=0.0, help="focal en pixeles (sale de --dist)")
ap.add_argument("--dist", type=float, default=0.0, help="distancia real camara-tag para calibrar fx (m)")
ap.add_argument("--n", type=int, default=30, help="cuadros a leer")
a = ap.parse_args()

cam = cv2.VideoCapture(a.dev, cv2.CAP_V4L2)
cam.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cam.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
if not cam.isOpened():
    raise SystemExit(f"No se pudo abrir /dev/video{a.dev}. Prueba con --dev 1")
det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11),
                              cv2.aruco.DetectorParameters())
s = a.tam / 2
obj = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], dtype=np.float32)  # orden de esquinas de aruco

lados, img = [], None
t0 = time.time()
for k in range(a.n):
    ok, img = cam.read()
    if not ok:
        print("no llega imagen")
        continue
    h, w = img.shape[:2]
    esquinas, ids, _ = det.detectMarkers(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
    if ids is None:
        print(f"cuadro {k}: sin tag")
        continue
    cv2.aruco.drawDetectedMarkers(img, esquinas, ids)
    for c, i in zip(esquinas, ids.ravel()):
        c = c.reshape(4, 2)
        lado = np.mean([np.linalg.norm(c[j] - c[(j + 1) % 4]) for j in range(4)])
        lados.append(lado)
        txt = f"cuadro {k}: tag {i}  lado {lado:.1f} px  centro ({c[:, 0].mean():.0f}, {c[:, 1].mean():.0f})"
        if a.fx > 0:
            K = np.array([[a.fx, 0, w / 2], [0, a.fx, h / 2], [0, 0, 1]], dtype=np.float64)
            ok, rv, tv = cv2.solvePnP(obj, c.astype(np.float32), K, None, flags=cv2.SOLVEPNP_ITERATIVE)
            R, _ = cv2.Rodrigues(rv)
            p = -R.T @ tv.ravel()                       # camara en el marco del tag (z sale del tag, hacia el carrito)
            eje = R.T @ np.array([0.0, 0.0, 1.0])       # hacia donde mira la camara, en el marco del tag
            giro = math.degrees(math.atan2(eje[0], -eje[2]))
            txt += f"  ->  dist {p[2] * 100:.1f} cm  lat {p[0] * 100:+.1f} cm  giro {giro:+.1f} deg"
        print(txt)
print(f"{a.n} cuadros en {time.time() - t0:.1f} s; imagen {img.shape[1] if img is not None else '?'}x"
      f"{img.shape[0] if img is not None else '?'}")
if lados and a.dist > 0:
    fx = np.median(lados) * a.dist / a.tam
    print(f"fx = {fx:.0f} px  (usar: --fx {fx:.0f})")
if img is not None:
    cv2.imwrite("prueba_tag.jpg", img)
    print("imagen guardada en prueba_tag.jpg")
cam.release()
