#!/usr/bin/env python3
"""Broker MQTT 3.1.1 minimo, solo con la libreria estandar, para probar sin internet.

En la carrera se usa el broker del curso (Mosquitto en la PC de Race Control). Este sirve para
probar en el laboratorio: corre en la Raspberry (fuera o dentro del contenedor) y la laptop y el
robot se conectan a 10.42.0.1:1883.

Soporta lo que usa el reto: CONNECT (con Last Will), PUBLISH QoS 0 y 1, mensajes retenidos,
SUBSCRIBE con comodines + y #, UNSUBSCRIBE, PINGREQ y DISCONNECT. A los suscriptores les
entrega todo con QoS 0 (en una red local no se pierden mensajes).

    python3 broker_prueba.py            # escucha en 0.0.0.0:1883
"""
import asyncio
import struct
import sys

retenidos = {}       # topico -> payload
clientes = {}        # id -> Cliente


def coincide(filtro, topico):
    f, t = filtro.split("/"), topico.split("/")
    for i, parte in enumerate(f):
        if parte == "#":
            return True
        if i >= len(t) or (parte != "+" and parte != t[i]):
            return False
    return len(f) == len(t)


def paquete(tipo_flags, cuerpo):
    n, largo = len(cuerpo), bytearray()
    while True:                                  # largo restante en base 128
        b, n = n % 128, n // 128
        largo.append(b | (0x80 if n else 0))
        if not n:
            return bytes([tipo_flags]) + bytes(largo) + cuerpo


def texto(b, i):
    n = struct.unpack(">H", b[i:i + 2])[0]
    return b[i + 2:i + 2 + n], i + 2 + n


class Cliente:
    def __init__(self, w):
        self.w, self.subs, self.will, self.ident = w, set(), None, None

    def enviar(self, topico, payload, retain=False):
        cuerpo = struct.pack(">H", len(topico)) + topico.encode() + payload
        self.w.write(paquete(0x30 | (1 if retain else 0), cuerpo))


def publicar(topico, payload, retain):
    if retain:
        if payload:
            retenidos[topico] = payload
        else:
            retenidos.pop(topico, None)
    for c in list(clientes.values()):
        if any(coincide(f, topico) for f in c.subs):
            try:
                c.enviar(topico, payload)
            except Exception:
                pass


async def leer_paquete(r):
    b1 = (await r.readexactly(1))[0]
    mult, largo = 1, 0
    while True:
        d = (await r.readexactly(1))[0]
        largo += (d & 0x7F) * mult
        mult *= 128
        if not d & 0x80:
            break
    return b1, await r.readexactly(largo)


async def atender(r, w):
    c = Cliente(w)
    keepalive, limpio = 60, False
    try:
        while True:
            b1, cuerpo = await asyncio.wait_for(leer_paquete(r), timeout=keepalive * 1.5 + 1)
            tipo = b1 >> 4
            if tipo == 1:                        # CONNECT
                _, i = texto(cuerpo, 0)
                banderas = cuerpo[i + 1]
                keepalive = struct.unpack(">H", cuerpo[i + 2:i + 4])[0] or 60
                ident, i = texto(cuerpo, i + 4)
                c.ident = ident.decode() or f"anon-{id(c)}"
                if banderas & 0x04:              # Last Will
                    wt, i = texto(cuerpo, i)
                    wm, i = texto(cuerpo, i)
                    c.will = (wt.decode(), wm, bool(banderas & 0x20))
                viejo = clientes.get(c.ident)
                if viejo:
                    viejo.w.close()
                clientes[c.ident] = c
                w.write(b"\x20\x02\x00\x00")
                print(f"conectado {c.ident}", flush=True)
            elif tipo == 3:                      # PUBLISH
                qos, retain = (b1 >> 1) & 3, bool(b1 & 1)
                topico, i = texto(cuerpo, 0)
                if qos:
                    pid = cuerpo[i:i + 2]
                    i += 2
                    w.write(b"\x40\x02" + pid)   # PUBACK
                publicar(topico.decode(), cuerpo[i:], retain)
            elif tipo == 8:                      # SUBSCRIBE
                pid, i, otorgados = cuerpo[:2], 2, bytearray()
                while i < len(cuerpo):
                    f, i = texto(cuerpo, i)
                    i += 1                       # qos pedido
                    c.subs.add(f.decode())
                    otorgados.append(0)
                    for t, p in list(retenidos.items()):
                        if coincide(f.decode(), t):
                            c.enviar(t, p, retain=True)
                w.write(paquete(0x90, pid + bytes(otorgados)))
            elif tipo == 10:                     # UNSUBSCRIBE
                pid, i = cuerpo[:2], 2
                while i < len(cuerpo):
                    f, i = texto(cuerpo, i)
                    c.subs.discard(f.decode())
                w.write(b"\xb0\x02" + pid)
            elif tipo == 12:                     # PINGREQ
                w.write(b"\xd0\x00")
            elif tipo == 14:                     # DISCONNECT
                limpio = True
                break
            await w.drain()
    except (asyncio.IncompleteReadError, asyncio.TimeoutError, ConnectionError, OSError):
        pass
    finally:
        if clientes.get(c.ident) is c:
            del clientes[c.ident]
        if c.will and not limpio:                # cayo sin despedirse: se publica su Last Will
            publicar(*c.will)
        print(f"desconectado {c.ident}{'' if limpio else ' (sin aviso)'}", flush=True)
        w.close()


async def main(puerto):
    srv = await asyncio.start_server(atender, "0.0.0.0", puerto)
    print(f"broker de prueba escuchando en 0.0.0.0:{puerto}", flush=True)
    async with srv:
        await srv.serve_forever()


if __name__ == "__main__":
    asyncio.run(main(int(sys.argv[1]) if len(sys.argv) > 1 else 1883))
