"""Segmentación de una superficie transitable a partir de XYZ, RGB y gravedad."""

from dataclasses import dataclass
from math import cos, radians

import numpy as np

from .geometria import OBSTACULO, SUELO


@dataclass(frozen=True)
class Plano:
    normal: np.ndarray
    punto: np.ndarray

    def distancia(self, puntos):
        return np.einsum('ij,j->i', puntos - self.punto, self.normal)

    def altura(self, xy):
        return self.punto[2] - np.einsum(
            '...i,i->...', xy - self.punto[:2], self.normal[:2]) / self.normal[2]


def ajustar_plano(puntos, origen, tolerancia, pendiente):
    """Busca apoyo espacial cerca de la altura esperable de unas gafas."""
    if len(puntos) < 45:
        return None
    rng = np.random.default_rng(17)
    muestra = puntos[rng.choice(len(puntos), min(len(puntos), 2048), replace=False)] - origen
    a, b, c = muestra[rng.integers(len(muestra), size=(112, 3))].transpose(1, 0, 2)
    normales = np.cross(b - a, c - a)
    normas = np.linalg.norm(normales, axis=1)
    vertical = cos(radians(pendiente))
    buenas = (normas > 1e-6) & (abs(normales[:, 2]) >= vertical * normas)
    normales = normales[buenas] / normas[buenas, None]
    normales *= np.sign(normales[:, 2:3])
    alturas = np.einsum('ij,ij->i', normales, a[buenas])
    candidatas = (alturas < -0.60 * normales[:, 2]) & (alturas > -2.40 * normales[:, 2])
    normales, alturas = normales[candidatas], alturas[candidatas]
    if not len(normales):
        return None

    residuos = np.einsum('ij,kj->ik', muestra, normales) - alturas
    apoyos = abs(residuos) <= tolerancia
    votos = apoyos.sum(axis=0)
    minimo = max(35, len(muestra) * 0.07, votos.max() * 0.28)
    orden = np.argsort(-votos, kind='stable')
    mejor = None
    altura_mejor = float('inf')
    for i in orden[:24]:
        if votos[i] < minimo:
            break
        altura = alturas[i] / normales[i, 2]
        if altura >= altura_mejor - 2 * tolerancia:
            continue
        grupo = muestra[apoyos[:, i]]
        centro = grupo.mean(axis=0)
        centrados = grupo - centro
        valores, vectores = np.linalg.eigh(centrados.T @ centrados / len(grupo))
        normal = vectores[:, 0] * np.sign(vectores[2, 0])
        if normal[2] < vertical or valores[1] < 0.045:
            continue
        altura = float(normal @ centro / normal[2])
        if -2.40 < altura < -0.60 and altura < altura_mejor - 2 * tolerancia:
            mejor = Plano(normal, centro + origen)
            altura_mejor = altura
    return mejor


def segmentar(puntos, rgb, origen, tolerancia, pendiente, filtro_verde):
    clases = np.full(len(puntos), OBSTACULO, dtype=np.uint32)
    plano = ajustar_plano(puntos, origen, tolerancia, pendiente)
    if plano is None:
        return clases, None

    alturas = plano.distancia(puntos)
    piso = abs(alturas) <= tolerancia
    # Una pared puede tocar el plano. El apoyo vertical por encima de ese
    # contacto veta la columna, incluso cuando sus puntos bajos son coplanares.
    elevadas = (alturas > max(0.06, 2.5 * tolerancia)) & (alturas < 1.8)
    if piso.any() and elevadas.any():
        celdas = np.floor((puntos[:, :2] - origen[:2]) / 0.12).astype(np.int64)
        dx, dy = celdas.T
        columnas = dx + dy * (int(dx.max()) - int(dx.min()) + 1)
        piso &= ~np.isin(columnas, columnas[elevadas])
    if filtro_verde and rgb is not None:
        r, g, b = rgb.astype(np.int16).T
        piso &= (g - np.maximum(r, b)) <= np.maximum(14, 0.1 * g)
    clases[piso] = SUELO
    return clases, plano
