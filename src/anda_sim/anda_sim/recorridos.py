"""Curvas que definen la forma del sendero exterior."""

from dataclasses import dataclass

import numpy as np


def bezier(*puntos):
    """Muestrea un tramo cúbico con tangentes definidas por sus controles."""
    t = np.linspace(0.0, 1.0, 55)[:, None]
    a, b, c, d = np.asarray(puntos, dtype=float)
    return (1 - t)**3 * a + 3 * (1 - t)**2 * t * b + 3 * (1 - t) * t**2 * c + t**3 * d


def unir(*tramos):
    return np.concatenate([tramos[0], *(tramo[1:] for tramo in tramos[1:])])


@dataclass(frozen=True)
class Recorrido:
    centro: np.ndarray
    distancia: np.ndarray

    @classmethod
    def desde(cls, puntos):
        distancias = np.linalg.norm(np.diff(puntos, axis=0), axis=1)
        return cls(puntos, np.r_[0.0, np.cumsum(distancias)])

    @property
    def longitud(self):
        return float(self.distancia[-1])

    def xy(self, distancia):
        return np.stack([
            np.interp(distancia, self.distancia, self.centro[:, i]) for i in range(2)
        ], axis=-1)


ENTRADA = bezier((-2.1, -0.6), (-0.3, -0.6), (1.3, 0.0), (2.7, 0.0))
CURVAS_PAVIMENTO = (
    Recorrido.desde(unir(
        ENTRADA,
        bezier((2.7, 0), (4.2, 0), (4.5, 3.35), (6.8, 3.55)),
        bezier((6.8, 3.55), (9.1, 3.75), (11.0, 2.0), (14.1, 2.15)),
    )),
    Recorrido.desde(unir(
        ENTRADA,
        bezier((2.7, 0), (4.45, 0), (4.3, -3.4), (7.0, -3.35)),
        bezier((7.0, -3.35), (10.25, -3.28), (11.5, -4.0), (13.8, -2.9)),
    )),
)
