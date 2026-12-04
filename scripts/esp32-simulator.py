#!/usr/bin/env python3
"""Simulador TCP de un ESP32 con seis articulaciones.

Permite probar la pestaña «Enlace» de RobotCraft sin hardware. Implementa el
mismo protocolo de texto que el firmware de ``firmware/esp32/robotcraft_tcp``.

Uso:
    python3 scripts/esp32-simulator.py
    python3 scripts/esp32-simulator.py --host 127.0.0.1 --port 4210
"""

from __future__ import annotations

import argparse
import math
import socket
import sys
import time

PROTOCOL = "1"
JOINT_LIMIT = 170.0


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def format_state(q: list[float]) -> str:
    return "STATE " + " ".join(f"{value:.2f}" for value in q)


def main() -> int:
    parser = argparse.ArgumentParser(description="Simulador ESP32 para RobotCraft")
    parser.add_argument("--host", default="0.0.0.0", help="interfaz de escucha")
    parser.add_argument("--port", type=int, default=4210, help="puerto TCP")
    parser.add_argument(
        "--speed",
        type=float,
        default=90.0,
        help="velocidad de las articulaciones en grados por segundo",
    )
    args = parser.parse_args()

    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind((args.host, args.port))
    server.listen(1)
    print(f"Simulador RobotCraft escuchando en {args.host}:{args.port}")
    print("Pulsa Ctrl+C para salir.")

    try:
        while True:
            client, peer = server.accept()
            client.settimeout(0.05)
            client.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            print(f"Cliente conectado: {peer[0]}:{peer[1]}")

            current = [0.0] * 6
            target = [0.0] * 6
            buffer = b""
            last_state = 0.0
            last_tick = time.monotonic()

            try:
                client.sendall(f"HELLO ROBOTCRAFT {PROTOCOL} ESP32-Simulador\n".encode())
                while True:
                    now = time.monotonic()
                    dt = min(now - last_tick, 0.1)
                    last_tick = now

                    for index in range(6):
                        delta = target[index] - current[index]
                        step = args.speed * dt
                        current[index] += clamp(delta, -step, step)

                    if now - last_state >= 0.1:
                        client.sendall((format_state(current) + "\n").encode())
                        last_state = now

                    try:
                        chunk = client.recv(4096)
                    except socket.timeout:
                        continue
                    if not chunk:
                        break

                    buffer += chunk
                    while b"\n" in buffer:
                        raw, buffer = buffer.split(b"\n", 1)
                        line = raw.decode("utf-8", errors="replace").strip()
                        if not line:
                            continue
                        print(f"RX: {line}")

                        if line.startswith("Q "):
                            parts = line.split()
                            if len(parts) != 7:
                                client.sendall(b"ERR Q necesita 6 angulos\n")
                                continue
                            try:
                                values = [float(value) for value in parts[1:]]
                            except ValueError:
                                client.sendall(b"ERR angulo no numerico\n")
                                continue
                            if any(not math.isfinite(value) for value in values):
                                client.sendall(b"ERR angulo no finito\n")
                                continue
                            if any(abs(value) > JOINT_LIMIT for value in values):
                                client.sendall(b"ERR limite articular superado\n")
                                continue
                            target = values
                            client.sendall(b"ACK Q\n")
                        elif line == "STOP":
                            target = current.copy()
                            client.sendall(b"ACK STOP\n")
                        elif line == "PING":
                            client.sendall(b"PONG\n")
                        else:
                            client.sendall(b"ERR comando desconocido\n")
            except (ConnectionError, OSError):
                pass
            finally:
                client.close()
                print("Cliente desconectado.")
    except KeyboardInterrupt:
        print("\nSimulador detenido.")
    finally:
        server.close()

    return 0


if __name__ == "__main__":
    sys.exit(main())
