#!/usr/bin/env python3
"""GranPrix capytown_G3 · Percepcion: nodo camara_apriltag.

Lee la camara con OpenCV, busca AprilTag 36h11 y publica donde esta la CAMARA respecto al tag
(nombre y topico de la arquitectura del curso: camara_apriltag -> /tag/pose).

    publica /tag/pose (geometry_msgs/PoseStamped), una vez por tag visto:
        header.frame_id = "tag<ID>"
        pose.position.x = dist : distancia de la camara al plano del tag (m)
        pose.position.y = lat  : + si la camara esta a la DERECHA del centro del tag (m)
        orientacion (yaw) = giro : + si la camara apunta a la DERECHA del tag (rad)

Necesita camara.yaml de calibrar_camara.py (K y distorsion del lente).
    python3 camara_apriltag.py --ros-args -p calib:=camara.yaml

Video en vivo para el tablero (MJPEG): http://IP_DEL_CARRO:8081/video  (-p video_port:=0 lo apaga)
"""
import math
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped


class CamaraAprilTag(Node):
    def __init__(self):
        super().__init__("camara_apriltag")
        self.declare_parameters("", [("dev", 0), ("calib", "camara.yaml"), ("tam", 0.06), ("hz", 15.0), ("video_port", 8081)])
        g = lambda n: self.get_parameter(n).value
        fs = cv2.FileStorage(g("calib"), cv2.FILE_STORAGE_READ)
        self.K, self.D = fs.getNode("K").mat(), fs.getNode("dist").mat()
        fs.release()
        if self.K is None:
            raise SystemExit(f"No se pudo leer {g('calib')}: corre primero calibrar_camara.py")
        s = float(g("tam")) / 2
        self.obj = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], dtype=np.float32)
        self.det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11),
                                           cv2.aruco.DetectorParameters())
        self.cam = cv2.VideoCapture(int(g("dev")), cv2.CAP_V4L2)
        self.cam.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.cam.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        self.cam.set(cv2.CAP_PROP_BUFFERSIZE, 1)          # siempre el cuadro mas nuevo
        if not self.cam.isOpened():
            raise SystemExit(f"No se pudo abrir /dev/video{g('dev')}")
        self.pub = self.create_publisher(PoseStamped, "/tag/pose", 10)
        self.create_timer(1.0 / float(g("hz")), self.loop)
        self.ultimas = {}                   # por tag: ultimas lecturas, para mostrar la mediana
        self.jpg = None                     # ultimo cuadro en JPEG, para el video en vivo
        if int(g("video_port")):
            self.servir_video(int(g("video_port")))
        self.get_logger().info(f"camara_apriltag listo: fx {self.K[0, 0]:.0f} fy {self.K[1, 1]:.0f} -> /tag/pose")

    def servir_video(self, puerto):
        nodo = self

        class Video(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def do_GET(self):
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=cuadro")
                self.end_headers()
                try:
                    while True:
                        j = nodo.jpg
                        if j is not None:
                            self.wfile.write(b"--cuadro\r\nContent-Type: image/jpeg\r\n\r\n" + j + b"\r\n")
                        threading.Event().wait(0.1)          # ~10 cuadros por segundo
                except (BrokenPipeError, ConnectionResetError):
                    pass

        srv = ThreadingHTTPServer(("0.0.0.0", puerto), Video)
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        self.get_logger().info(f"video en vivo: http://IP_DEL_CARRO:{puerto}/video")

    def loop(self):
        ok, img = self.cam.read()
        if not ok:
            return
        esquinas, ids, _ = self.det.detectMarkers(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
        self.publicar_video(img, esquinas, ids)
        if ids is None:
            return
        for c, i in zip(esquinas, ids.ravel()):
            ok, rv, tv = cv2.solvePnP(self.obj, c.reshape(4, 2).astype(np.float32), self.K, self.D,
                                      flags=cv2.SOLVEPNP_ITERATIVE)
            if not ok:
                continue
            R, _ = cv2.Rodrigues(rv)
            p = -R.T @ tv.ravel()                       # camara en el marco del tag (z sale del tag)
            eje = R.T @ np.array([0.0, 0.0, 1.0])       # hacia donde mira la camara
            giro = math.atan2(eje[0], -eje[2])
            m = PoseStamped()
            m.header.stamp = self.get_clock().now().to_msg()
            m.header.frame_id = f"tag{int(i)}"
            m.pose.position.x, m.pose.position.y = float(p[2]), float(p[0])
            m.pose.orientation.z, m.pose.orientation.w = math.sin(giro / 2), math.cos(giro / 2)
            self.pub.publish(m)
            u = self.ultimas.setdefault(int(i), [])
            u.append((p[2] * 100, p[0] * 100, math.degrees(giro)))
            if len(u) >= 30:                    # cada ~2 s: mediana de las ultimas 30 lecturas de ese tag
                d, l, g = np.median(np.array(u), axis=0)
                self.get_logger().info(f"tag {int(i)} (mediana de 30): dist {d:.1f} cm  lat {l:+.1f} cm  giro {g:+.1f} deg")
                u.clear()


    def publicar_video(self, img, esquinas, ids):
        v = img.copy()
        if ids is not None:
            cv2.aruco.drawDetectedMarkers(v, esquinas, ids)
        ok, j = cv2.imencode(".jpg", v, [cv2.IMWRITE_JPEG_QUALITY, 60])
        if ok:
            self.jpg = j.tobytes()


def main():
    rclpy.init()
    n = CamaraAprilTag()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.cam.release()


if __name__ == "__main__":
    main()
