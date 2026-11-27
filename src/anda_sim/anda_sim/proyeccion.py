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
        borde = 2 / focal
        self.apertura = ((abs(u) <= limite_x) & (abs(v) <= limite_y)).ravel()
        self.indices = np.flatnonzero(self.apertura)
        self.marco = self.apertura & (
            (abs(u) >= limite_x - borde) | (abs(v) >= limite_y - borde)).ravel()

    def componer(self, fondo, origen, rotacion, marcas, opacidad, mostrar_marco, profundidad=None):
        """Proyecta en función de la pose estimada y la óptica, sobre cualquier fondo."""
        imagen = fondo.copy()
        rayos = self.rayos[self.indices] @ rotacion
        intensidad = np.zeros(len(self.indices))
        limite = None if profundidad is None else profundidad[self.indices] + 0.045
        for extremos, alfa, ancho, color in marcas:
            a, b = extremos
            delta = b - a
            horizontal = np.hypot(*delta[:2])
            if horizontal < 1e-6:
                continue
            transversal = np.array([-delta[1], delta[0], 0.0]) / horizontal
            normal = np.cross(delta, transversal)
            denominador = np.einsum('ij,j->i', rayos, normal)
            distancia = np.divide((a - origen) @ normal, denominador,
                                  out=np.zeros_like(denominador),
                                  where=abs(denominador) > 1e-8)
            local = origen - a + rayos * distancia[:, None]
            avance = np.einsum('ij,j->i', local, delta) / (delta @ delta)
            lateral = np.einsum('ij,j->i', local, transversal)
            cubierta = ((distancia > 0.05) & (avance >= 0.0) & (avance <= 1.0)
                        & (abs(lateral) <= ancho / 2) & (alfa > intensidad))
            if limite is not None:
                cubierta &= distancia <= limite
            intensidad[cubierta] = alfa
            mezcla = opacidad * alfa
            pixeles = self.indices[cubierta]
            imagen[pixeles] = fondo[pixeles] * (1 - mezcla) + np.asarray(color) * mezcla
        if mostrar_marco:
            imagen[self.marco] = (0, 215, 255)
        return imagen
