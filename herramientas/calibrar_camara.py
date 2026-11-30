#!/usr/bin/env python3
"""GranPrix capytown_G3 · Percepcion: calibracion de la camara con un tablero de ajedrez (sin ROS).

Tablero: tablero_9x6_25mm.pdf impreso al 100 % (9 x 6 esquinas interiores, cuadros de 25 mm).
El script toma una vista cada vez que ve el tablero completo (como maximo una por segundo).
Mueve el TABLERO frente a la camara: cerca, lejos, a los lados, en las esquinas de la imagen e
inclinado unos 20-30 grados. Al juntar las vistas calcula fx, fy, cx, cy y la distorsion del
lente y las guarda en camara.yaml.

    python3 calibrar_camara.py                  # 20 vistas
    python3 calibrar_camara.py --vistas 25
"""
import argparse
import time

import cv2
import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("--dev", type=int, default=0)
ap.add_argument("--vistas", type=int, default=20)
ap.add_argument("--cuadro", type=float, default=0.025, help="lado de un cuadro (m)")
a = ap.parse_args()

PAT = (9, 6)
obj = np.zeros((PAT[0] * PAT[1], 3), np.float32)
obj[:, :2] = np.mgrid[0:PAT[0], 0:PAT[1]].T.reshape(-1, 2) * a.cuadro

cam = cv2.VideoCapture(a.dev, cv2.CAP_V4L2)
cam.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cam.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
if not cam.isOpened():
    raise SystemExit(f"No se pudo abrir /dev/video{a.dev}")

pts_obj, pts_img, t_ultima, gris = [], [], 0.0, None
print(f"Mueve el tablero frente a la camara. Faltan {a.vistas} vistas...")
while len(pts_img) < a.vistas:
    ok, img = cam.read()
    if not ok:
        continue
    gris = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    if time.time() - t_ultima < 1.0:
        continue
    hallado, esq = cv2.findChessboardCorners(gris, PAT, cv2.CALIB_CB_FAST_CHECK)
    if not hallado:
        continue
    esq = cv2.cornerSubPix(gris, esq, (5, 5), (-1, -1),
                           (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01))
    pts_obj.append(obj)
    pts_img.append(esq)
    t_ultima = time.time()
    c = esq.reshape(-1, 2).mean(axis=0)
    print(f"vista {len(pts_img)}/{a.vistas}  centro del tablero ({c[0]:.0f}, {c[1]:.0f}) -> muevelo a otro lugar")
    if len(pts_img) == 1:
        cv2.imwrite("calib_vista1.jpg", cv2.drawChessboardCorners(img, PAT, esq, True))
cam.release()

h, w = gris.shape
err, K, dist, _, _ = cv2.calibrateCamera(pts_obj, pts_img, (w, h), None, None)
print(f"error de reproyeccion: {err:.2f} px  (bueno si es < 0.5)")
print(f"fx {K[0, 0]:.1f}  fy {K[1, 1]:.1f}  cx {K[0, 2]:.1f}  cy {K[1, 2]:.1f}")
print("distorsion k1 k2 p1 p2 k3:", np.round(dist.ravel(), 4).tolist())
fs = cv2.FileStorage("camara.yaml", cv2.FILE_STORAGE_WRITE)
fs.write("ancho", w)
fs.write("alto", h)
fs.write("K", K)
fs.write("dist", dist)
fs.write("error_px", float(err))
fs.release()
print("guardado en camara.yaml")
