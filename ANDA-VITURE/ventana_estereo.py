"""Vista de diagnóstico local para el par estéreo procesado por ANDA."""

import argparse
import time
import tkinter as tk
from pathlib import Path

from PIL import Image, ImageTk


def read_frame(path):
    with path.open("rb") as stream:
        if stream.readline() != b"P6\n":
            raise ValueError("Formato de imagen inválido")
        messages = []
        line = stream.readline()
        while line.startswith(b"# "):
            messages.append(line[2:].rstrip().decode())
            line = stream.readline()
        width, height = map(int, line.split())
        if stream.readline() != b"255\n":
            raise ValueError("Formato de color inválido")
        image = Image.frombytes("RGB", (width, height), stream.read())
    return image, "\n".join(messages)


class StereoWindow:
    def __init__(self, root, path):
        self.root = root
        self.path = path
        self.stamp = None
        self.image = None
        self.photo = None
        self.detail = ""
        self.size = None
        root.title("ANDA · Diagnóstico de cámaras")
        root.configure(bg="#101722")
        width = min(1160, root.winfo_screenwidth() - 60)
        height = min(630, root.winfo_screenheight() - 100)
        root.geometry(f"{width}x{height}+30+35")
        root.minsize(620, 380)

        def label(parent, text, color="#eef4fb", size=12, **kwargs):
            return tk.Label(parent, text=text, bg="#101722", fg=color,
                            font=("DejaVu Sans", size), **kwargs)

        label(root, "Cámaras estéreo VITURE", size=19).pack(anchor="w", padx=18, pady=(12, 3))
        labels = tk.Frame(root, bg="#101722")
        labels.pack(fill="x", padx=18)
        labels.columnconfigure((0, 1), weight=1, uniform="camera")
        label(labels, "Izquierda", "#b4c4d6").grid(row=0, column=0)
        label(labels, "Derecha", "#b4c4d6").grid(row=0, column=1)
        self.canvas = tk.Canvas(root, bg="#070b11", highlightthickness=0)
        self.canvas.pack(fill="both", expand=True, padx=18, pady=5)
        self.view = self.canvas.create_image(0, 0, anchor="center")
        self.waiting = self.canvas.create_text(
            0, 0, text="Esperando imágenes de las cámaras…", fill="#b4c4d6",
            font=("DejaVu Sans", 12),
        )
        legend = tk.Frame(root, bg="#101722")
        legend.pack(fill="x", padx=18, pady=(3, 0))
        for text, color in (
            ("● Suelo", "#3cff73"), ("● Elevado sobre el suelo", "#ff5055"),
            ("● Profundidad sin clasificar", "#4cb2ff"),
        ):
            label(legend, text, color, size=10).pack(side="left", padx=(0, 16))
        self.status = label(root, "", "#b4c4d6", size=10, justify="left")
        self.status.pack(fill="x", anchor="w", padx=18, pady=(5, 9))
        self.refresh()

    def refresh(self):
        stale = True
        changed = False
        try:
            stat = self.path.stat()
            stale = time.time() - stat.st_mtime > 2.0
            if stat.st_mtime_ns != self.stamp:
                self.image, self.detail = read_frame(self.path)
                self.stamp = stat.st_mtime_ns
                changed = True
        except (OSError, ValueError):
            pass

        width, height = self.canvas.winfo_width(), self.canvas.winfo_height()
        if changed or (width, height) != self.size:
            self.size = width, height
            self.canvas.coords(self.waiting, width / 2, height / 2)
            self.canvas.coords(self.view, width / 2, height / 2)
            if self.image is not None and width > 1 and height > 1:
                scale = min(width / self.image.width, height / self.image.height)
                size = (max(1, round(self.image.width * scale)),
                        max(1, round(self.image.height * scale)))
                self.photo = ImageTk.PhotoImage(self.image.resize(size, Image.Resampling.BILINEAR))
                self.canvas.itemconfigure(self.view, image=self.photo)
                self.canvas.itemconfigure(self.waiting, state="hidden")
        if stale:
            shown = "Sin imágenes recientes" if self.image is not None else "Esperando la primera captura"
        else:
            shown = self.detail
        self.status.configure(text=shown, wraplength=max(100, width - 10), anchor="w")
        self.root.after(120, self.refresh)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("frame", type=Path)
    args = parser.parse_args()
    root = tk.Tk()
    StereoWindow(root, args.frame)
    root.mainloop()


if __name__ == "__main__":
    main()
