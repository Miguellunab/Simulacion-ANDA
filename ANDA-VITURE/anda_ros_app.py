#!/usr/bin/env python3
"""Ejecuta el visor estéreo, el receptor BLE y el nodo de control ROS 2."""

import argparse
import json
import os
import selectors
import signal
import socketserver
import subprocess
import sys
import tempfile
import time
from pathlib import Path

from gi.repository import GLib
from pygame import mixer

from musica import Music
from visor_ble import Receiver, describe


ROOT = Path(__file__).resolve().parent
CONTAINER = "anda-viture-ros"
COMMANDS = {"calibrar", "camaras on", "camaras off", "salir"}


class Control(socketserver.StreamRequestHandler):
    def handle(self):
        self.connection.settimeout(0.25)
        try:
            command = self.rfile.readline(128).decode("ascii").strip()
            response = self.server.command(command)
            self.wfile.write((json.dumps(response) + "\n").encode())
        except (OSError, UnicodeError):
            pass


class App:
    def __init__(self, args):
        self.args = args
        self.music = Music(args.music_root)
        self.last_command = None
        self.pose_time = 0.0
        self.telemetry = {"inclinacion": None, "mirando_abajo": False, "pares_estereo": 0,
                          "puntos_suelo": 0, "marcas": 0, "camaras": False}

    def receive(self, packet):
        self.last_command = describe(packet)
        self.music.command(packet)
        print(f"[BLE] {self.last_command} | {packet.hex(' ').upper()}", flush=True)

    def command(self, command):
        if command == "estado":
            return {**self.telemetry, "comando_ble": self.last_command,
                    "pista": self.music.track.name if self.music.track else None,
                    "reproduciendo": self.music.playing, "error_audio": self.music.error}
        if command.startswith("altura "):
            try:
                valid = 1.0 <= float(command[7:]) <= 2.4
            except ValueError:
                valid = False
        else:
            valid = command in COMMANDS
        if not valid:
            return {"ok": False, "mensaje": "Comando inválido"}
        try:
            os.write(self.command_fd, (command + "\n").encode())
        except OSError:
            return {"ok": False, "mensaje": "El visor ya no está ejecutándose"}
        return {"ok": True, "mensaje": f"Enviado al visor: {command}"}

    def handle_line(self, line):
        if not line.startswith("@estado "):
            print(line, flush=True)
            return
        try:
            values, _, detail = line.partition("\t")
            stable, pitch, looking_down, pairs, points, marks, preview, matches, age, pose_source = values.split()[1:]
            self.telemetry = {
                "inclinacion": float(pitch) if stable == "1" else None,
                "mirando_abajo": looking_down == "1",
                "pares_estereo": int(pairs), "puntos_suelo": int(points),
                "marcas": int(marks), "camaras": preview == "1",
                "correspondencias": int(matches), "edad_estereo_ms": int(age),
                "fuente_pose": pose_source,
                "detalle": detail,
            }
        except ValueError:
            return
        self.pose_time = time.monotonic()

    def loop(self, control, ros, receiver):
        context = GLib.MainContext.default()
        buffer = b""
        with selectors.DefaultSelector() as selector:
            selector.register(control, selectors.EVENT_READ, "control")
            selector.register(self.renderer.stdout, selectors.EVENT_READ, "visor")
            while self.renderer.poll() is None:
                if ros.poll() is not None:
                    raise RuntimeError("El contenedor ROS 2 terminó antes que el visor")
                if receiver.error:
                    raise RuntimeError(f"BLE: {receiver.error}")
                for _ in range(32):
                    if not context.pending():
                        break
                    context.iteration(False)
                for key, _ in selector.select(timeout=0.025):
                    if key.data == "control":
                        control.handle_request()
                    else:
                        chunk = os.read(key.fd, 8192)
                        if not chunk:
                            selector.unregister(key.fileobj)
                        buffer += chunk
                        while b"\n" in buffer:
                            line, buffer = buffer.split(b"\n", 1)
                            self.handle_line(line.decode(errors="replace"))
                fresh = time.monotonic() - self.pose_time < 0.5
                if not fresh:
                    self.telemetry.update(inclinacion=None, mirando_abajo=False, marcas=0)
                self.music.update(fresh and self.telemetry["mirando_abajo"])
        return self.renderer.returncode

    def run(self):
        with tempfile.TemporaryDirectory(prefix="anda-viture-") as runtime:
            with socketserver.UnixStreamServer(f"{runtime}/control.sock", Control) as control:
                control.command = self.command
                control.timeout = 0
                cidfile = Path(runtime) / "container-id"
                receiver = Receiver(self.receive)
                self.renderer = ros = desktop = None
                command_read, self.command_fd = os.pipe()
                try:
                    try:
                        renderer_args = [
                            ROOT / "build/estereo/anda-viture", "--calibration", self.args.calibration,
                            "--eye-height", str(self.args.eye_height), "--control-fd", str(command_read),
                        ]
                        if self.args.desktop:
                            frame = Path(runtime) / "estereo.ppm"
                            renderer_args.extend(("--debug-frame", frame))
                        self.renderer = subprocess.Popen(
                            renderer_args,
                            stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                            pass_fds=(command_read,),
                        )
                    finally:
                        os.close(command_read)
                    os.set_blocking(self.command_fd, False)
                    if self.args.desktop:
                        desktop = subprocess.Popen(
                            [sys.executable, ROOT / "ventana_estereo.py", frame],
                            stdin=subprocess.DEVNULL,
                        )
                    ros = subprocess.Popen([
                        "docker", "run", "--rm", "--init", "--network", "none",
                        "--name", CONTAINER, "--cidfile", str(cidfile),
                        "--user", f"{os.getuid()}:{os.getgid()}",
                        "-e", "ROS_HOME=/tmp/ros", "-e", "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST",
                        "-v", f"{ROOT}/anda_ros_node.py:/anda/node.py:ro",
                        "-v", f"{runtime}:/control:ro", "ros:jazzy-ros-base",
                        "python3", "-u", "/anda/node.py",
                        "--ros-args", "-p", f"altura_ocular:={self.args.eye_height}",
                    ], stdin=subprocess.DEVNULL)
                    return self.loop(control, ros, receiver)
                finally:
                    os.close(self.command_fd)
                    if desktop and desktop.poll() is None:
                        desktop.terminate()
                        desktop.wait()
                    receiver.close()
                    if mixer.get_init():
                        mixer.quit()
                    if self.renderer and self.renderer.poll() is None:
                        self.renderer.terminate()
                        try:
                            self.renderer.wait(timeout=8)
                        except subprocess.TimeoutExpired:
                            self.renderer.kill()
                            self.renderer.wait()
                    if ros:
                        if cidfile.exists() and cidfile.read_text().strip():
                            subprocess.run(["docker", "stop", "--time", "3",
                                            cidfile.read_text().strip()], check=False)
                        if ros.poll() is None:
                            ros.terminate()
                        ros.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--eye-height", type=float, default=1.65)
    parser.add_argument("--calibration", type=Path,
                        default=ROOT / "estereo/calibration/luma-ultra-640x480.json")
    parser.add_argument("--music-root", type=Path, default=Path("/home/arduino/ANDA/Canciones"))
    parser.add_argument("--desktop", action="store_true", help="abrir la vista estéreo en el escritorio")
    args = parser.parse_args()
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    try:
        return App(args).run()
    except KeyboardInterrupt:
        return 0
    except (OSError, RuntimeError) as error:
        print(f"[ANDA] {error}", flush=True)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
