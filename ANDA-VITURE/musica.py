"""Selección de canciones ANDA y reproducción por la salida local de Linux."""

import re
from pathlib import Path

from pygame import mixer


GENRE_DIRS = (
    "cristiana", "cumbia", "disco", "electronica", "jazz", "jpop", "metal",
    "oriental", "orquesta", "rock", "ryb", "salsa", "samba", "tango",
)
EXTENSIONS = {".mp3", ".wav", ".flac", ".ogg"}


def bpm(path):
    numbers = re.findall(r"\d+", path.stem)
    return int(numbers[-1]) if numbers else None


class Music:
    def __init__(self, root):
        self.root = Path(root)
        self.genre = None
        self.speed = 2
        self.index = 0
        self.songs = []
        self.track = None
        self.loaded = None
        self.playing = False
        self.armed = True
        self.error = None

    def select(self):
        self.track = None
        if not self.songs:
            return
        versions = sorted(
            (path for path in self.songs[self.index].iterdir()
             if path.is_file() and path.suffix.lower() in EXTENSIONS),
            key=lambda path: path.name.casefold(),
        )
        ranked = sorted(((bpm(path), path) for path in versions if bpm(path) is not None),
                        key=lambda item: item[0])
        if not ranked:
            self.track = versions[len(versions) // 2]
        elif self.speed == 1:
            self.track = ranked[0][1]
        elif self.speed == 3:
            self.track = ranked[-1][1]
        else:
            midpoint = (ranked[0][0] + ranked[-1][0]) / 2
            self.track = min(ranked, key=lambda item: abs(item[0] - midpoint))[1]

    def command(self, packet):
        if not packet:
            return
        code = packet[0]
        value = packet[1] if len(packet) > 1 else 0
        previous = self.track
        if code == 1:
            self.armed = True
        elif code == 2:
            self.armed = False
        elif code in (3, 4) and self.songs:
            self.index = (self.index + (1 if code == 3 else -1)) % len(self.songs)
            self.select()
        elif code == 0x10 and 1 <= value <= len(GENRE_DIRS):
            if self.genre != value:
                self.genre = value
                directory = self.root / GENRE_DIRS[value - 1]
                self.songs = sorted(
                    (path for path in directory.iterdir()
                     if path.is_dir() and any(
                         file.is_file() and file.suffix.lower() in EXTENSIONS
                         for file in path.iterdir()
                     )),
                    key=lambda path: (0, int(path.name)) if path.name.isdecimal()
                    else (1, path.name.casefold()),
                ) if directory.is_dir() else []
                self.index = 0
                self.select()
        elif code == 0x11 and value in (1, 2, 3):
            self.speed = value
            self.select()
        if previous != self.track or code == 1:
            self.error = None

    def update(self, looking_down):
        wanted = looking_down and self.armed and self.track is not None
        if not wanted or self.loaded != self.track:
            if self.playing:
                mixer.music.pause()
                self.playing = False
                print("[AUDIO] Pausa", flush=True)
        if not wanted or self.playing or self.error:
            return
        try:
            if not mixer.get_init():
                mixer.init()
            if self.loaded == self.track:
                mixer.music.unpause()
            else:
                mixer.music.load(str(self.track))
                mixer.music.set_volume(0.45)
                mixer.music.play(loops=-1)
                self.loaded = self.track
            self.playing = True
            print(f"[AUDIO] Reproduciendo {self.track.name}", flush=True)
        except (OSError, RuntimeError) as error:
            self.error = str(error)
            print(f"[AUDIO] {self.error}", flush=True)
