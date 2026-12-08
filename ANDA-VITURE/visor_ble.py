#!/usr/bin/env python3
"""Muestra en las VITURE las escrituras BLE de la aplicación ANDA."""

import argparse
import os
import signal
import sys
from pathlib import Path

import dbus
import dbus.mainloop.glib
import dbus.service
from gi.repository import GLib
import pygame

from carina import Carina
from musica import Music


BLUEZ = "org.bluez"
PROPERTIES = "org.freedesktop.DBus.Properties"
OBJECTS = "org.freedesktop.DBus.ObjectManager"
GATT = "org.bluez.GattManager1"
ADVERTISING = "org.bluez.LEAdvertisingManager1"
SERVICE = "org.bluez.GattService1"
CHARACTERISTIC = "org.bluez.GattCharacteristic1"
ADVERTISEMENT = "org.bluez.LEAdvertisement1"
ROOT = "/org/anda/viture"
SERVICE_PATH = ROOT + "/service0"
WRITE_PATH = SERVICE_PATH + "/command0"
ADVERTISEMENT_PATH = ROOT + "/advertisement0"
SERVICE_UUID = "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
WRITE_UUID = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
LINE_ON = -20.0
LINE_OFF = -17.0

COMMANDS = {1: "Reproducir", 2: "Pausar", 3: "Siguiente", 4: "Anterior"}
GENRES = (
    "Cristiana", "Cumbia", "Disco", "Electrónica", "Jazz", "J-Pop", "Metal",
    "Oriental", "Orquesta", "Rock", "R&B", "Salsa", "Samba", "Tango",
)
SPEEDS = ("Lenta", "Normal", "Rápida")


def describe(data):
    if not data:
        return "Paquete vacío"
    command = data[0]
    if command in COMMANDS:
        return COMMANDS[command]
    if command in (0x10, 0x11):
        label, choices = ("Género", GENRES) if command == 0x10 else ("Velocidad", SPEEDS)
        if len(data) < 2:
            return f"{label}: falta el ID"
        index = data[1]
        value = choices[index - 1] if 1 <= index <= len(choices) else f"ID {index}"
        return f"{label}: {value}"
    return f"Comando 0x{command:02X}"


class PropertiesObject(dbus.service.Object):
    def __init__(self, bus, path, interface, properties):
        super().__init__(bus, path)
        self.interface = interface
        self.properties = properties

    @dbus.service.method(PROPERTIES, in_signature="s", out_signature="a{sv}")
    def GetAll(self, interface):
        return self.properties if interface == self.interface else {}


class Command(PropertiesObject):
    def __init__(self, bus, on_packet):
        super().__init__(bus, WRITE_PATH, CHARACTERISTIC, {
            "UUID": WRITE_UUID,
            "Service": dbus.ObjectPath(SERVICE_PATH),
            "Flags": dbus.Array(["write", "write-without-response"], signature="s"),
        })
        self.on_packet = on_packet

    @dbus.service.method(CHARACTERISTIC, in_signature="aya{sv}", out_signature="")
    def WriteValue(self, value, options):
        self.on_packet(bytes(value))


class Application(dbus.service.Object):
    def __init__(self, bus, on_packet):
        super().__init__(bus, ROOT)
        self.service = PropertiesObject(bus, SERVICE_PATH, SERVICE, {
            "UUID": SERVICE_UUID,
            "Primary": dbus.Boolean(True),
        })
        self.command = Command(bus, on_packet)

    @dbus.service.method(OBJECTS, out_signature="a{oa{sa{sv}}}")
    def GetManagedObjects(self):
        return {
            SERVICE_PATH: {SERVICE: self.service.properties},
            WRITE_PATH: {CHARACTERISTIC: self.command.properties},
        }


class Advertisement(PropertiesObject):
    def __init__(self, bus):
        super().__init__(bus, ADVERTISEMENT_PATH, ADVERTISEMENT, {
            "Type": "peripheral",
            "LocalName": "ANDA",
            "ServiceUUIDs": dbus.Array([SERVICE_UUID], signature="s"),
        })

    @dbus.service.method(ADVERTISEMENT)
    def Release(self):
        print("[BLE] BlueZ retiró el anuncio", flush=True)


class Receiver:
    def __init__(self, on_packet):
        dbus.mainloop.glib.DBusGMainLoop(set_as_default=True)
        bus = dbus.SystemBus(private=True)
        objects = dbus.Interface(bus.get_object(BLUEZ, "/"), OBJECTS)
        for path, interfaces in objects.GetManagedObjects().items():
            if GATT in interfaces and ADVERTISING in interfaces:
                adapter = bus.get_object(BLUEZ, path)
                break
        else:
            raise RuntimeError("BlueZ no ofrece un adaptador BLE con GATT y publicidad")
        if not dbus.Interface(adapter, PROPERTIES).Get("org.bluez.Adapter1", "Powered"):
            raise RuntimeError("Bluetooth está apagado")
        self.bus = bus
        self.gatt = dbus.Interface(adapter, GATT)
        self.advertising = dbus.Interface(adapter, ADVERTISING)
        self.app = Application(bus, on_packet)
        self.ad = Advertisement(bus)
        self.state = "Iniciando Bluetooth…"
        self.error = None
        self.gatt.RegisterApplication(ROOT, {}, reply_handler=self.advertise,
                                      error_handler=self.failed)

    def advertise(self):
        self.advertising.RegisterAdvertisement(
            ADVERTISEMENT_PATH, {}, reply_handler=self.ready, error_handler=self.failed,
        )

    def ready(self):
        self.state = "Esperando un comando del teléfono…"
        print("[BLE] ANDA anunciado. Esperando escrituras GATT.", flush=True)

    def failed(self, error):
        self.error = error

    def close(self):
        # BlueZ retira el anuncio y el servicio al cerrar su conexión D-Bus.
        self.bus.close()


def viture_card():
    connected = [
        path.parent for path in Path("/sys/class/drm").glob("card*-*/status")
        if path.read_text().strip() == "connected"
    ]
    if len(connected) != 1 or b"VITURE" not in (connected[0] / "edid").read_bytes():
        raise RuntimeError("Conecta las VITURE como única pantalla de la UNO Q")
    return connected[0].name.split("-", 1)[0].removeprefix("card")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--demo", action="store_true", help="simular inclinación y comandos BLE")
    parser.add_argument("--music-root", default="/home/arduino/ANDA/Canciones")
    parser.add_argument("--frames", type=int, default=0, help="salir tras N cuadros (pruebas)")
    args = parser.parse_args()
    if os.environ.get("SDL_VIDEODRIVER") != "dummy" or not args.demo:
        os.environ["SDL_KMSDRM_DEVICE_INDEX"] = viture_card()
        os.environ["SDL_VIDEODRIVER"] = "kmsdrm"

    pygame.display.init()
    receiver = None
    glasses = None
    try:
        screen = pygame.display.set_mode((0, 0), pygame.FULLSCREEN)
        pygame.mouse.set_visible(False)
        pygame.font.init()
        height = screen.get_height()
        title = pygame.font.Font(None, height // 18)
        large = pygame.font.Font(None, height // 10)
        small = pygame.font.Font(None, height // 26)
        clock = pygame.time.Clock()
        running = True
        count = 0
        data = None
        looking_down = False
        music = Music(args.music_root)

        def receive(packet):
            nonlocal count, data
            count += 1
            data = packet
            music.command(packet)
            source = "DEMO" if args.demo else "BLE"
            print(f"[{source}] #{count} {describe(packet)} | {packet.hex(' ').upper()}", flush=True)

        def stop(_signal, _frame):
            nonlocal running
            running = False

        def draw(font, message, y, color):
            line = font.render(message, True, color)
            screen.blit(line, line.get_rect(center=(screen.get_width() // 2, int(height * y))))

        signal.signal(signal.SIGINT, stop)
        signal.signal(signal.SIGTERM, stop)
        context = GLib.MainContext.default()
        if not args.demo:
            receiver = Receiver(receive)
            glasses = Carina()
        print(f"[VISOR] {pygame.display.get_driver()} {screen.get_width()}x{height}", flush=True)
        frame = 0
        while running:
            for event in pygame.event.get():
                if event.type == pygame.QUIT or (
                    event.type == pygame.KEYDOWN and event.key in (pygame.K_ESCAPE, pygame.K_q)
                ):
                    running = False
            for _ in range(32):
                if not context.pending():
                    break
                context.iteration(False)
            if receiver and receiver.error:
                raise RuntimeError(f"No se pudo iniciar el servidor BLE: {receiver.error}")
            if args.demo:
                if frame == 0:
                    receive(b"\x10\x0a")
                pitch = -25.0 if 30 <= frame % 90 < 60 else -3.0
            else:
                pitch = glasses.pitch()

            threshold = LINE_OFF if looking_down else LINE_ON
            down_now = pitch is not None and pitch <= threshold
            if down_now != looking_down:
                looking_down = down_now
                angle = "sin pose" if pitch is None else f"{pitch:+.1f}°"
                print(f"[CARINA] {angle} | línea {'visible' if looking_down else 'oculta'}", flush=True)
            music.update(looking_down)

            screen.fill((0, 0, 0))
            draw(title, "ANDA  /  VITURE", 0.22, (95, 231, 237))
            pose_label = "Esperando pose de las VITURE…" if pitch is None else f"Inclinación {pitch:+.1f}°"
            draw(small, pose_label, 0.30, (210, 223, 230))
            if data is None:
                draw(small, receiver.state, 0.49, (255, 255, 255))
            else:
                draw(large, describe(data), 0.43, (255, 255, 255))
                hex_preview = data[:24].hex(" ").upper() or "(vacío)"
                if len(data) > 24:
                    hex_preview += " …"
                draw(small, hex_preview, 0.57, (210, 223, 230))
                label = "Demostración" if args.demo else "Recibido del teléfono"
                draw(small, f"{label}  /  #{count}  /  {len(data)} bytes", 0.69, (95, 231, 237))
            if music.error:
                track_label = "Error de reproducción (ver terminal)"
            elif music.track:
                status = "Sonando" if music.playing else "En espera" if music.armed else "En pausa"
                track_label = f"{status}  /  {music.track.stem}"
            else:
                track_label = "Elige un género en la app"
            draw(small, track_label, 0.76, (210, 223, 230))
            if looking_down:
                width = screen.get_width()
                pygame.draw.line(screen, (110, 244, 248),
                                 (width // 4, int(height * 0.83)),
                                 (width * 3 // 4, int(height * 0.83)),
                                 max(3, height // 95))
            pygame.display.flip()
            frame += 1
            if args.frames and frame >= args.frames:
                break
            clock.tick(30)
    finally:
        if receiver:
            receiver.close()
        pygame.quit()
        if glasses:
            glasses.close()


if __name__ == "__main__":
    try:
        main()
    except (OSError, RuntimeError, dbus.DBusException, pygame.error) as error:
        print(f"[ANDA] {error}", file=sys.stderr)
        sys.exit(1)
