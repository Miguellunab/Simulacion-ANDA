"""Escenas visibles y superficies interceptables de la cámara sintética."""

from dataclasses import dataclass
from functools import lru_cache

import numpy as np

from .geometria import CESPED, OBSTACULO, PARED, SUELO
from .recorridos import CURVAS_PAVIMENTO


ALTURA_SUELO = 0.15
FONDO = (32, 40, 51)
PORCELANA = (197, 203, 202)
JUNTAS_PISO = (145, 157, 155)
PARED_INTERIOR = (91, 114, 138)
ZOCALO = (61, 75, 93)
MADERA = (161, 115, 77)
MADERA_OSCURA = (120, 80, 57)
SALVIA = (105, 130, 118)
CESPED_RGB = (86, 133, 73)
PAVIMENTO = (184, 177, 159)
RADIO_PAVIMENTO = 1.05
PASO_MASCARA = 0.04


@dataclass(frozen=True)
class Caja:
    minimo: tuple
    maximo: tuple
    clase: int
    color: tuple
    pendiente: float = 0.0

    def altura(self, x):
        return self.maximo[2] + self.pendiente * (x - self.maximo[0])


def caja(x0, y0, x1, y1, bajo, alto, color, clase=OBSTACULO):
    return Caja((x0, y0, ALTURA_SUELO + bajo), (x1, y1, ALTURA_SUELO + alto),
                clase, color)


def silla(x, y, color):
    return (
        caja(x, y, x + 0.48, y + 0.46, 0.43, 0.51, color),
        caja(x, y + 0.40, x + 0.48, y + 0.46, 0.51, 0.92, color),
        *(caja(x + dx, y + dy, x + dx + 0.055, y + dy + 0.055, 0, 0.43, MADERA_OSCURA)
          for dx in (0.025, 0.40) for dy in (0.025, 0.38)),
    )


def arbol(x, y):
    return (
        caja(x - 0.14, y - 0.14, x + 0.14, y + 0.14, 0, 2.5, MADERA_OSCURA),
        caja(x - 0.68, y - 0.64, x + 0.68, y + 0.64, 1.75, 2.65, (63, 105, 62)),
        caja(x - 0.52, y - 0.49, x + 0.53, y + 0.52, 2.5, 3.15, (95, 143, 73)),
    )


INTERIOR = (
    caja(-2.2, -4.8, 12.0, 4.8, -0.16, 0, PORCELANA, SUELO),
    caja(-2.2, 4.66, 12.0, 4.85, 0, 2.2, PARED_INTERIOR, PARED),
    caja(11.85, -4.8, 12.05, 4.8, 0, 2.2, PARED_INTERIOR, PARED),
    caja(-2.2, 4.59, 11.85, 4.66, 0, 0.10, ZOCALO, PARED),
    caja(11.78, -4.8, 11.85, 4.59, 0, 0.10, ZOCALO, PARED),
    # Tabique central y mobiliario a los lados de los recorridos.
    caja(5.0, -0.81, 8.35, 0.86, 0, 1.72, PARED_INTERIOR, PARED),
    caja(5.0, 0.86, 8.35, 0.94, 0, 0.10, ZOCALO, PARED),
    caja(5.0, -0.89, 8.35, -0.81, 0, 0.10, ZOCALO, PARED),
    caja(9.35, 3.77, 11.15, 4.49, 0.67, 0.77, MADERA),
    caja(9.45, 3.86, 11.05, 4.43, 0, 0.67, MADERA_OSCURA),
    *silla(7.2, 2.72, (145, 111, 89)),
    *silla(3.9, 3.7, SALVIA),
    *silla(10.0, 3.25, (145, 111, 89)),
    caja(4.75, -4.52, 7.15, -3.35, 0.04, 0.51, SALVIA),
    caja(4.75, -4.52, 7.15, -4.22, 0.51, 0.89, (86, 108, 98)),
    caja(4.75, -4.22, 5.0, -3.35, 0.51, 0.68, (86, 108, 98)),
    caja(6.9, -4.22, 7.15, -3.35, 0.51, 0.68, (86, 108, 98)),
    caja(1.2, -4.58, 2.58, -3.76, 0, 0.58, MADERA),
    caja(1.15, -4.65, 2.63, -3.71, 0.58, 0.65, (192, 149, 106)),
)

EXTERIOR = (
    caja(-2.65, -6.15, 15.35, 6.15, -0.21, 0, CESPED_RGB, CESPED),
    *arbol(3.05, 3.42),
    *arbol(8.6, 5.5),
    *arbol(12.9, -5.15),
    caja(5.7, -1.1, 6.55, -0.48, 0, 0.36, (135, 126, 109)),
    caja(5.84, -1.06, 6.47, -0.52, 0.36, 0.54, (155, 144, 124)),
    caja(8.3, -3.12, 8.93, -2.57, 0, 0.57, MADERA),
    caja(9.05, 2.4, 10.8, 2.77, 0.45, 0.55, MADERA),
    caja(9.05, 2.4, 10.8, 2.49, 0.55, 0.95, MADERA_OSCURA),
    caja(9.15, 2.45, 9.30, 2.72, 0, 0.45, (76, 79, 75)),
    caja(10.55, 2.45, 10.7, 2.72, 0, 0.45, (76, 79, 75)),
    *(caja(11.9, y, 12.1, y + 0.20, 0, 0.79, (213, 131, 58))
      for y in (1.37, 3.08, -2.90)),
)
ESTRES = (
    *INTERIOR,
    caja(2.30, -0.90, 2.55, 0.90, 0, 0.065, PORCELANA),
    caja(3.25, 0.30, 4.75, 2.45, 0, 0.43, PORCELANA),
)
LABORATORIO = (
    *INTERIOR[:3],
    caja(2.55, -4.8, 2.82, -0.43, 0, 2.2, PARED_INTERIOR, PARED),
    caja(2.55, 0.43, 2.82, 4.66, 0, 2.2, PARED_INTERIOR, PARED),
    Caja((3.12, -0.81, ALTURA_SUELO - 0.035), (5.12, 0.81, ALTURA_SUELO + 0.22),
         SUELO, PORCELANA, 0.11),
    caja(5.12, -0.81, 7.10, 0.81, -0.02, 0.22, PORCELANA, SUELO),
    caja(1.76, 1.00, 3.10, 2.08, 0.70, 0.77, PORCELANA),
    *(caja(x, y, x + 0.07, y + 0.07, 0.0, 0.70, SALVIA)
      for x in (1.78, 3.00) for y in (1.01, 2.00)),
    caja(1.92, -0.97, 2.04, -0.84, 0, 0.072, PORCELANA),
)
CAJAS = {'interior': INTERIOR, 'exterior': EXTERIOR, 'estres': ESTRES,
         'laboratorio': LABORATORIO}


def altura_terreno(xy, cajas):
    xy = np.asarray(xy)
    altura = np.full(xy.shape[:-1], ALTURA_SUELO)
    for caja in cajas[1:]:
        if caja.clase == SUELO:
            dentro = ((xy >= caja.minimo[:2]) & (xy <= caja.maximo[:2])).all(axis=-1)
            altura = np.where(dentro, caja.altura(xy[..., 0]), altura)
    return altura


def distancia_al_tramo(puntos, a, b):
    vector = b - a
    t = np.clip(np.sum((puntos - a) * vector, axis=-1) / (vector @ vector), 0, 1)
    return np.linalg.norm(puntos - (a + t[..., None] * vector), axis=-1)


class Pavimento:
    """Huella de ambos senderos sobre el césped, compartida por RGB y etiquetas."""

    def __init__(self):
        suelo = EXTERIOR[0]
        self.origen = np.asarray(suelo.minimo[:2])
        tamano = np.asarray(suelo.maximo[:2]) - self.origen
        self.mascara = np.zeros(np.ceil(tamano / PASO_MASCARA).astype(int), dtype=bool)
        self.caminos = tuple(
            rama.xy(np.linspace(0, rama.longitud, int(rama.longitud / 0.19) + 1))
            for rama in CURVAS_PAVIMENTO
        )
        for camino in self.caminos:
            for a, b in zip(camino[:-1], camino[1:]):
                inicio = np.floor((np.minimum(a, b) - RADIO_PAVIMENTO - self.origen)
                                  / PASO_MASCARA).astype(int)
                fin = np.ceil((np.maximum(a, b) + RADIO_PAVIMENTO - self.origen)
                              / PASO_MASCARA).astype(int)
                inicio = np.maximum(inicio, 0)
                fin = np.minimum(fin, self.mascara.shape)
                ix, iy = np.mgrid[inicio[0]:fin[0], inicio[1]:fin[1]]
                centros = self.origen + (np.stack([ix, iy], axis=-1) + 0.5) * PASO_MASCARA
                self.mascara[ix, iy] |= distancia_al_tramo(centros, a, b) <= RADIO_PAVIMENTO

    def contiene(self, puntos):
        indices = np.floor((puntos - self.origen) / PASO_MASCARA).astype(int)
        validos = ((indices >= 0) & (indices < self.mascara.shape)).all(axis=1)
        resultado = np.zeros(len(puntos), dtype=bool)
        ix, iy = indices[validos].T
        resultado[validos] = self.mascara[ix, iy]
        return resultado

    def triangulos(self):
        # Une las celdas contiguas de la máscara en tiras. La malla y la nube
        # comparten así exactamente el mismo límite entre sendero y césped.
        vertices = []
        for ix, fila in enumerate(self.mascara):
            cambios = np.flatnonzero(np.diff(np.r_[False, fila, False]))
            for j, k in cambios.reshape(-1, 2):
                x0, y0 = self.origen + np.array([ix, j]) * PASO_MASCARA
                x1, y1 = self.origen + np.array([ix + 1, k]) * PASO_MASCARA
                vertices.extend([(x0, y0), (x1, y0), (x1, y1),
                                 (x0, y0), (x1, y1), (x0, y1)])
        return vertices


@lru_cache(maxsize=1)
def pavimento():
    return Pavimento()
