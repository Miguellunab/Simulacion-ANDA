"""Óptica de la cámara sintética y composición monocular de las gafas."""

from dataclasses import dataclass
from math import hypot, radians, tan

import numpy as np


@dataclass(frozen=True)
class PlanoImagen:
    ancho: int
    alto: int
    fx: float
    fy: float

    @property
    def cx(self):
        return (self.ancho - 1) / 2

    @property
    def cy(self):
        return (self.alto - 1) / 2

    def tangentes(self):
        return np.meshgrid((np.arange(self.ancho) - self.cx) / self.fx,
                           (np.arange(self.alto) - self.cy) / self.fy)

    def rayos(self):
        u, v = self.tangentes()
        rayos = np.stack((u.ravel(), v.ravel(), np.ones(u.size)), axis=1)
        return rayos / np.linalg.norm(rayos, axis=1, keepdims=True)

    def regiones(self, origen, rotacion, vertices, pixeles):
        """Limita los rayos por los que una caja podría aparecer en la imagen."""
        local = (vertices - origen) @ rotacion.T
        regiones = []
        for caja in local:
            profundidad = caja[:, 0]
            if np.all(profundidad <= 0):
                regiones.append(None)
                continue
            if np.any(profundidad <= 0.10):
                regiones.append(slice(None))
                continue
            u = self.cx - self.fx * caja[:, 1] / profundidad
            v = self.cy - self.fy * caja[:, 2] / profundidad
            x0, y0 = np.maximum(np.floor([u.min(), v.min()]).astype(int) - 1, 0)
            x1, y1 = np.minimum(np.ceil([u.max(), v.max()]).astype(int) + 2, [self.ancho, self.alto])
            regiones.append(pixeles[y0:y1, x0:x1].ravel() if x0 < x1 and y0 < y1 else None)
        return regiones


class VistaGafas:
    def __init__(self, fov_horizontal, fov_diagonal):
        ancho, alto = 320, 200
        focal = (ancho - 1) / (2 * tan(radians(fov_horizontal) / 2))
        self.plano = PlanoImagen(ancho, alto, focal, focal)
        self.rayos = self.plano.rayos()[:, [2, 0, 1]] * [1, -1, -1]
        self.pixeles = np.arange(ancho * alto).reshape(alto, ancho)
        u, v = self.plano.tangentes()
        aspecto = 1920 / 1200
        limite_y = tan(radians(fov_diagonal) / 2) / hypot(aspecto, 1)
        limite_x = limite_y * aspecto
        borde = 1 / focal
        self.apertura = ((abs(u) <= limite_x) & (abs(v) <= limite_y)).ravel()
        self.marco = self.apertura & (
            (abs(u) >= limite_x - borde) | (abs(v) >= limite_y - borde)).ravel()

    def componer(self, fondo, indices_suelo, suelo, marcas, opacidad, mostrar_marco):
        imagen = fondo.copy()
        dentro = self.apertura[indices_suelo]
        indices = indices_suelo[dentro]
        xy = suelo[dentro, :2]
        intensidad = np.zeros(len(indices))
        for extremos, alfa, ancho in marcas:
            a, b = extremos
            delta = b - a
            longitud = np.hypot(*delta)
            if longitud < 1e-6:
                continue
            dx, dy = delta / longitud
            x, y = (xy - a).T
            avance = x * dx + y * dy
            lateral = x * dy - y * dx
            cubierta = (avance >= 0.0) & (avance <= longitud) & (abs(lateral) <= ancho / 2)
            intensidad[cubierta] = np.maximum(intensidad[cubierta], alfa)

        visibles = intensidad > 0.0
        pixeles = indices[visibles]
        alfa = opacidad * intensidad[visibles, None]
        imagen[pixeles] = imagen[pixeles] * (1.0 - alfa) + [0, 171, 255] * alfa
        if mostrar_marco:
            imagen[self.marco] = 0.70 * imagen[self.marco] + 0.30 * np.array([196, 220, 231])
        return imagen
