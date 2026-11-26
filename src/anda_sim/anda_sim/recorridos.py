"""Rutas de la simulación y geometría de marcas, independientes de la cámara."""

from dataclasses import dataclass

import numpy as np


PASO_DEMO = 0.64
SEMILARGO_MARCA = 0.57
SEMILARGO_SALA = 2.8
SEMILARGO_RAMAL_INTERIOR = 1.55
RAMAS = ('izquierda', 'derecha')
ESCENARIOS = ('interior', 'exterior')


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

    def rumbo(self, distancia):
        delta = self.xy(np.asarray(distancia) + 0.04) - self.xy(np.asarray(distancia) - 0.04)
        return np.arctan2(delta[..., 1], delta[..., 0])

    def marcas(self, distancias, semilargo=SEMILARGO_MARCA):
        centros = self.xy(distancias)
        angulos = self.rumbo(distancias)
        normales = np.stack([-np.sin(angulos), np.cos(angulos)], axis=-1)
        extension = np.asarray(semilargo)[..., None] * normales
        return np.stack([centros - extension, centros + extension], axis=1)

    def limitar_en_curva(self, distancias, semilargo):
        giro = self.rumbo(distancias + 0.25) - self.rumbo(distancias - 0.25)
        giro = np.abs(np.arctan2(np.sin(giro), np.cos(giro)))
        # Un tramo que se acerca al centro de curvatura puede cruzar la marca vecina.
        limite = 0.38 / np.maximum(giro, 1e-6)
        return np.minimum(semilargo, limite)


@dataclass(frozen=True)
class Bifurcacion:
    comun: Recorrido
    ramas: dict

    def marcas(self, adaptable=False):
        fase = 0.48
        comun = np.arange(fase, self.comun.longitud, PASO_DEMO)
        ancho = SEMILARGO_SALA if adaptable else SEMILARGO_MARCA
        marcas = [self.comun.marcas(comun, ancho)]
        # Espera a que cada brazo se separe del otro para dibujar marcas distintas.
        for ramal in self.ramas.values():
            distancias = np.arange(fase, ramal.longitud - 0.16, PASO_DEMO)
            separacion = self.comun.longitud + 1.30
            distancias = distancias[distancias > separacion]
            ancho = SEMILARGO_MARCA
            if adaptable:
                progreso = np.clip((distancias - separacion) / 1.65, 0, 1)
                ancho = ancho + progreso * (SEMILARGO_RAMAL_INTERIOR - ancho)
                ancho = ramal.limitar_en_curva(distancias, ancho)
            marcas.append(ramal.marcas(distancias, ancho))
        return np.concatenate(marcas)


def bifurcar(comun, izquierda, derecha):
    return Bifurcacion(Recorrido.desde(comun), {
        nombre: Recorrido.desde(unir(comun, tramo))
        for nombre, tramo in zip(RAMAS, (izquierda, derecha))
    })


RECORRIDOS = {
    'interior': bifurcar(
        bezier((-1.85, 0), (-0.55, 0), (0.9, 0), (2.0, 0)),
        unir(bezier((2.0, 0), (3.4, 0), (3.4, 2.3), (5.1, 2.3)),
             bezier((5.1, 2.3), (7.8, 2.3), (9.1, 2.55), (11.25, 2.85))),
        unir(bezier((2.0, 0), (3.45, 0), (3.35, -2.25), (5.5, -2.25)),
             bezier((5.5, -2.25), (7.7, -2.25), (9.5, -2.1), (11.45, -1.6))),
    ),
    'exterior': bifurcar(
        bezier((-2.1, -0.6), (-0.3, -0.6), (1.3, 0.0), (2.7, 0.0)),
        unir(bezier((2.7, 0), (4.2, 0), (4.5, 3.35), (6.8, 3.55)),
             bezier((6.8, 3.55), (9.1, 3.75), (11.0, 2.0), (14.1, 2.15))),
        unir(bezier((2.7, 0), (4.45, 0), (4.3, -3.4), (7.0, -3.35)),
             bezier((7.0, -3.35), (10.25, -3.28), (11.5, -4.0), (13.8, -2.9))),
    ),
}
