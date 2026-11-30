#!/usr/bin/env python3
"""GranPrix capytown_G3 · Percepcion: prueba de camara y AprilTag 36h11 (sin ROS).

Abre la camara con OpenCV, busca tags 36h11 y, si conoce fx, calcula donde esta la camara
respecto al tag con solvePnP. Guarda la ultima imagen con los tags marcados en prueba_tag.jpg.

    python3 prueba_tag.py                       # solo detecta: id, lado en pixeles
    python3 prueba_tag.py --dist 0.28           # calibra fx y fy con el tag a 28 cm, de frente y centrado
    python3 prueba_tag.py --fx 410 --fy 550     # pose: distancia, lateral y giro respecto al tag
    python3 prueba_tag.py --calib camara.yaml   # pose con la calibracion completa (corrige la distorsion)

La camara entrega 640x480 apretando una imagen 16:9: los pixeles no son cuadrados (fx != fy).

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
ap.add_argument("--fx", type=float, default=0.0, help="focal horizontal en pixeles (sale de --dist)")
ap.add_argument("--fy", type=float, default=0.0, help="focal vertical en pixeles (sale de --dist)")
ap.add_argument("--dist", type=float, default=0.0, help="distancia real camara-tag para calibrar fx (m)")
ap.add_argument("--calib", default="", help="camara.yaml de calibrar_camara.py (K y distorsion)")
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

anchos, altos, poses, img = [], [], [], None
Kc, Dc = None, None
if a.calib:
    fs = cv2.FileStorage(a.calib, cv2.FILE_STORAGE_READ)
    Kc, Dc = fs.getNode("K").mat(), fs.getNode("dist").mat()
    fs.release()
    print(f"calibracion: fx {Kc[0, 0]:.0f} fy {Kc[1, 1]:.0f} cx {Kc[0, 2]:.0f} cy {Kc[1, 2]:.0f}  k1 {Dc.ravel()[0]:+.3f}")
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
        ancho = (np.linalg.norm(c[0] - c[1]) + np.linalg.norm(c[3] - c[2])) / 2   # bordes de arriba y abajo
        alto = (np.linalg.norm(c[0] - c[3]) + np.linalg.norm(c[1] - c[2])) / 2    # bordes izquierdo y derecho
        anchos.append(ancho)
        altos.append(alto)
        txt = (f"cuadro {k}: tag {i}  ancho {ancho:.1f} px  alto {alto:.1f} px  "
               f"centro ({c[:, 0].mean():.0f}, {c[:, 1].mean():.0f})")
        if a.fx > 0 or Kc is not None:
            if Kc is not None:
                K, D = Kc, Dc
            else:
                fy = a.fy if a.fy > 0 else a.fx
                K, D = np.array([[a.fx, 0, w / 2], [0, fy, h / 2], [0, 0, 1]], dtype=np.float64), None
            ok, rv, tv = cv2.solvePnP(obj, c.astype(np.float32), K, D, flags=cv2.SOLVEPNP_ITERATIVE)
            R, _ = cv2.Rodrigues(rv)
            p = -R.T @ tv.ravel()                       # camara en el marco del tag (z sale del tag, hacia el carrito)
            eje = R.T @ np.array([0.0, 0.0, 1.0])       # hacia donde mira la camara, en el marco del tag
            giro = math.degrees(math.atan2(eje[0], -eje[2]))
            txt += f"  ->  dist {p[2] * 100:.1f} cm  lat {p[0] * 100:+.1f} cm  giro {giro:+.1f} deg"
            poses.append((p[2] * 100, p[0] * 100, giro))
            if abs(c[:, 1].mean() - h / 2) > 80 or abs(c[:, 0].mean() - w / 2) > 120:
                txt += "  (tag lejos del centro de la imagen: la medicion empeora)"
        print(txt)
print(f"{a.n} cuadros en {time.time() - t0:.1f} s; imagen {img.shape[1] if img is not None else '?'}x"
      f"{img.shape[0] if img is not None else '?'}")
if poses:
    d, l, g = np.median(np.array(poses), axis=0)
    print(f"MEDIANA: dist {d:.1f} cm   lat {l:+.1f} cm   giro {g:+.1f} deg   ({len(poses)} lecturas)")
if anchos and a.dist > 0:
    fx = np.median(anchos) * a.dist / a.tam
    fy = np.median(altos) * a.dist / a.tam
    print(f"fx = {fx:.0f} px   fy = {fy:.0f} px   (usar: --fx {fx:.0f} --fy {fy:.0f})   ancho/alto = {fx / fy:.2f}")
if img is not None:
    cv2.imwrite("prueba_tag.jpg", img)
    print("imagen guardada en prueba_tag.jpg")
cam.release()
