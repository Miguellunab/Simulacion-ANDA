"""Geometría radial en coordenadas métricas de un suelo con z = 0."""

from dataclasses import dataclass
from math import ceil, cos, floor, hypot, isclose, isfinite, sin, tau
from typing import Iterator


Punto = tuple[float, float, float]


@dataclass(frozen=True)
class ConfiguracionRadial:
    separacion_radial: float = 0.64
    separacion_lineas: float = 0.64
    separacion_puntos: float = 0.24
    radio_maximo: float = 4.0
    max_referencias: int = 16
    longitud: float = 1.10
    max_lineas: int = 6
    minimo_horizontal: float = 0.05

    def __post_init__(self):
        medidas = (self.separacion_radial, self.separacion_lineas, self.separacion_puntos,
                   self.radio_maximo, self.longitud)
        if not all(isfinite(medida) and medida > 0 for medida in medidas):
            raise ValueError('Las distancias y la longitud deben ser positivas y finitas.')
        salto = self.separacion_lineas / self.separacion_radial
        if not isfinite(salto) or salto < 1 - 1e-9 or not isclose(
                salto, round(salto), rel_tol=0, abs_tol=1e-9):
            raise ValueError('La separación de líneas debe ser un múltiplo de la separación radial.')
        if not 1 <= self.max_referencias <= 128 or not 1 <= self.max_lineas <= 128:
            raise ValueError('Los límites de referencias y líneas deben estar entre 1 y 128.')
        if not 0 < self.minimo_horizontal <= 1:
            raise ValueError('El mínimo horizontal debe estar en (0, 1].')
        muestras = sum(self.cantidad_puntos(radio) for _, radio in self.referencias())
        if muestras > 20000:
            raise ValueError('La configuración supera las 20 000 muestras de depuración.')

    def referencias(self) -> Iterator[tuple[int, float]]:
        cociente = min(self.max_referencias, self.radio_maximo / self.separacion_radial)
        for indice in range(1, floor(cociente + 1e-9) + 1):
            yield indice, indice * self.separacion_radial

    def cantidad_puntos(self, radio: float) -> int:
        # Se acota el cálculo antes de convertir a entero. El constructor valida el total.
        return max(3, ceil(min(20001, tau * radio / self.separacion_puntos)))


@dataclass(frozen=True)
class LineaRadial:
    indice: int
    tangencia: Punto
    inicio: Punto
    fin: Punto


def mirada_horizontal(frente: Punto, minimo: float) -> tuple[float, float] | None:
    x, y, z = frente
    horizontal = hypot(x, y)
    norma = hypot(horizontal, z)
    if not isfinite(norma) or norma == 0 or horizontal / norma < minimo:
        return None
    return x / horizontal, y / horizontal


class MallaRadial:
    def __init__(self, posicion_inicial: Punto, configuracion: ConfiguracionRadial):
        x, y, _ = posicion_inicial
        if not (isfinite(x) and isfinite(y)):
            raise ValueError('El centro necesita una posición de suelo finita.')
        self.centro = (x, y, 0.0)
        self.configuracion = configuracion
        self.referencias = tuple(configuracion.referencias())
        salto = round(configuracion.separacion_lineas / configuracion.separacion_radial)
        self._referencias_lineas = tuple(
            (indice, radio) for indice, radio in self.referencias if indice % salto == 0)

    def puntos(self, radio: float) -> Iterator[Punto]:
        """Muestras de depuración con separación aproximada por longitud de arco."""
        x, y, _ = self.centro
        total = self.configuracion.cantidad_puntos(radio)
        for indice in range(total):
            angulo = tau * indice / total
            yield x + radio * cos(angulo), y + radio * sin(angulo), 0.0

    def lineas(self, posicion: Punto, mirada: tuple[float, float] | None) -> tuple[LineaRadial, ...]:
        """Recibe la mirada horizontal unitaria. Devuelve las referencias por delante."""
        if mirada is None or not all(map(isfinite, posicion)):
            return ()
        x, y, _ = self.centro
        vx, vy = mirada
        avance = (posicion[0] - x) * vx + (posicion[1] - y) * vy
        mitad = self.configuracion.longitud / 2
        dx, dy = -vy * mitad, vx * mitad
        lineas = []
        for indice, radio in self._referencias_lineas:
            if radio <= avance + 1e-9:
                continue
            px, py = x + radio * vx, y + radio * vy
            lineas.append(LineaRadial(indice, (px, py, 0.0),
                                       (px - dx, py - dy, 0.0), (px + dx, py + dy, 0.0)))
            if len(lineas) == self.configuracion.max_lineas:
                break
        return tuple(lineas)
