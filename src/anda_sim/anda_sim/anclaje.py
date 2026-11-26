"""Mantiene las marcas confirmadas en el mundo y renueva el horizonte al caminar."""

from dataclasses import dataclass
from math import atan2, cos, degrees, floor, hypot, radians, sin

import numpy as np

from .corredor import CELDA, MARGEN, PASO_FILAS, trazar
from .geometria import SUELO


ESPACIADO = PASO_FILAS * CELDA
UMBRAL_GIRO = 20.0
MARGEN_PASO = 0.08
ESCALON = 0.045


def suavizar(fraccion):
    t = max(0.0, min(1.0, fraccion))
    return t * t * (3.0 - 2.0 * t)


@dataclass
class Marca:
    id: int
    mundo: tuple
    local: np.ndarray
    fila: int
    inicio: float
    entrada: float
    retiro: float | None = None
    salida: float = 0.0
    opacidad_retiro: float = 1.0

    def opacidad(self, ahora):
        if self.retiro is not None and ahora >= self.retiro:
            return self.opacidad_retiro * (
                1.0 - suavizar((ahora - self.retiro) / self.salida) if self.salida else 0.0)
        if ahora < self.inicio:
            return 0.0
        return suavizar((ahora - self.inicio) / self.entrada) if self.entrada else 1.0


class Trayecto:
    def __init__(self, origen, rumbo, nivel):
        self.origen = origen.copy()
        self.rumbo = rumbo
        self.nivel = nivel
        angulo = radians(rumbo)
        c, s = cos(angulo), sin(angulo)
        self.ejes = np.array([[c, -s], [s, c]])
        self.superada = None
        self.marcas = []

    def local(self, puntos):
        return np.einsum('...i,ij->...j', puntos[..., :2] - self.origen[:2], self.ejes)

    def candidatas(self, puntos, clases, posicion):
        # Desplaza la ventana de búsqueda por celdas enteras. La fase de todas
        # las filas y columnas de la rejilla queda fija para este trayecto.
        frente, lado = self.local(posicion)
        fila = floor(frente / ESPACIADO)
        celda = floor(lado / CELDA + 0.5)
        base = self.origen.copy()
        base[:2] += self.ejes @ [fila * ESPACIADO, celda * CELDA]
        extremos = trazar(puntos, clases, base, self.ejes[:, 0])
        for a, b in zip(extremos[::2], extremos[1::2]):
            local = self.local(np.array([a, b]))
            yield floor((local[0, 0] + CELDA / 2 + 1e-6) / ESPACIADO), (a, b), local

    def descartar(self, posicion, obstaculos, paso):
        frente, lado = self.local(posicion)
        bloqueos = self.local(obstaculos)
        referencia = (frente, lado)
        seguras = []
        for marca in self.marcas:
            profundidad = marca.local[0, 0]
            if paso and profundidad + MARGEN_PASO < frente:
                self.superada = marca.fila
                continue
            if marca_bloqueada(marca.local, bloqueos) or acceso_bloqueado(
                    referencia, marca.local, bloqueos):
                if paso:
                    break
                continue
            seguras.append(marca)
            referencia = (profundidad, marca.local[:, 1].mean())
        self.marcas = seguras


def marca_bloqueada(marca, bloqueos):
    frente, lado = bloqueos.T
    profundidad = marca[0, 0]
    return np.any((abs(frente - profundidad) <= MARGEN)
                  & (lado >= marca[0, 1] - MARGEN) & (lado <= marca[1, 1] + MARGEN))


def acceso_bloqueado(referencia, marca, bloqueos):
    """Busca evidencia nueva en el acceso a la marca, incluso entre dos líneas."""
    inicio, lado = referencia
    fin = marca[0, 0]
    if fin <= inicio:
        return False
    entre = bloqueos[(bloqueos[:, 0] >= inicio) & (bloqueos[:, 0] < fin)]
    centro = lado + (marca[:, 1].mean() - lado) * (entre[:, 0] - inicio) / (fin - inicio)
    return np.any(abs(entre[:, 1] - centro) <= CELDA / 2)


class Anclaje:
    def __init__(self):
        self.trayecto = None
        self.retirados = []
        self.sentido_giro = 0
        self.ultimo_giro_alto = None
        self.tiempo_giro = 0.0
        self.siguiente_id = 0

    def actualizar(self, puntos, clases, posicion, frente, ahora, ajustes):
        if hypot(*frente[:2]) < 1e-6:
            return
        rumbo = degrees(atan2(frente[1], frente[0]))
        suelos = puntos[clases == SUELO, 2]
        if self.trayecto is None:
            if not len(suelos):
                return
            self.trayecto = Trayecto(posicion, rumbo, np.median(suelos))

        z = puntos[:, 2] - self.trayecto.nivel
        obstaculos = puntos[((clases != SUELO) | (abs(z) > 0.035)) & (z <= 2.3)]
        self.trayecto.descartar(posicion, obstaculos, paso=True)
        for retirado in self.retirados:
            retirado.descartar(posicion, obstaculos, paso=False)

        if self.confirmar_giro(rumbo, ahora, ajustes) and len(suelos):
            nuevo = Trayecto(posicion, rumbo, np.median(suelos))
            self.extender(nuevo, puntos, clases, posicion, obstaculos, ahora, ajustes)
            if nuevo.marcas:
                self.retirar(ahora, ajustes['salida_ms'] / 1000)
                self.trayecto = nuevo
                self.sentido_giro = 0
                self.ultimo_giro_alto = None
                self.tiempo_giro = 0.0
                return
        self.extender(self.trayecto, puntos, clases, posicion, obstaculos, ahora, ajustes)

    def confirmar_giro(self, rumbo, ahora, ajustes):
        delta = (rumbo - self.trayecto.rumbo + 180.0) % 360.0 - 180.0
        sentido = 1 if delta > 0 else -1
        if (abs(delta) <= ajustes['zona_muerta_deg']
                or (sentido != self.sentido_giro and abs(delta) < 180 - UMBRAL_GIRO)):
            self.sentido_giro = 0
            self.ultimo_giro_alto = None
            self.tiempo_giro = 0.0
        if abs(delta) <= UMBRAL_GIRO:
            self.ultimo_giro_alto = None
            return False
        if self.ultimo_giro_alto is not None:
            self.tiempo_giro += ahora - self.ultimo_giro_alto
        self.sentido_giro = sentido
        self.ultimo_giro_alto = ahora
        return self.tiempo_giro >= ajustes['espera_giro_ms'] / 1000

    def extender(self, trayecto, puntos, clases, posicion, obstaculos, ahora, ajustes):
        ultima = trayecto.marcas[-1].fila if trayecto.marcas else trayecto.superada
        persona = trayecto.local(posicion)
        referencia = (persona if not trayecto.marcas else
                      (trayecto.marcas[-1].local[0, 0], trayecto.marcas[-1].local[:, 1].mean()))
        bloqueos = trayecto.local(obstaculos)
        entrada = ajustes['entrada_ms'] / 1000
        nuevas = 0
        for fila, mundo, local in trayecto.candidatas(puntos, clases, posicion):
            if local[0, 0] <= persona[0] or (ultima is not None and fila <= ultima):
                continue
            if marca_bloqueada(local, bloqueos) or acceso_bloqueado(referencia, local, bloqueos):
                break
            inicio = ahora + nuevas * min(ESCALON, entrada)
            trayecto.marcas.append(Marca(self.siguiente_id, mundo, local, fila, inicio, entrada))
            self.siguiente_id += 1
            nuevas += 1
            referencia = (local[0, 0], local[:, 1].mean())

    def retirar(self, ahora, salida):
        for indice, marca in enumerate(self.trayecto.marcas):
            retiro = ahora + indice * min(ESCALON, salida)
            marca.opacidad_retiro = marca.opacidad(retiro)
            marca.retiro = retiro
            marca.salida = salida
        self.retirados.append(self.trayecto)

    def visibles(self, ahora):
        for trayecto in self.retirados:
            trayecto.marcas = [m for m in trayecto.marcas if ahora < m.retiro + m.salida]
        self.retirados = [t for t in self.retirados if t.marcas]
        for trayecto in [*self.retirados, self.trayecto]:
            if trayecto is not None:
                for marca in trayecto.marcas:
                    opacidad = marca.opacidad(ahora)
                    if opacidad > 0.0:
                        yield marca.id, marca.mundo, opacidad
