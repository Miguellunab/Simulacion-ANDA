"""Estima suelo y distingue observaciones ocupadas de las ambiguas."""

from dataclasses import dataclass
from math import cos, radians

import numpy as np

from .geometria import DESCONOCIDO, OBSTACULO, SUELO


@dataclass(frozen=True)
class Plano:
    normal: np.ndarray
    punto: np.ndarray

    def distancia(self, puntos):
        return np.einsum('ij,j->i', puntos - self.punto, self.normal)

    def altura(self, xy):
        return self.punto[2] - np.einsum(
            '...i,i->...', xy - self.punto[:2], self.normal[:2]) / self.normal[2]


@dataclass(frozen=True)
class TramoSuelo:
    plano: Plano
    minimo: np.ndarray
    maximo: np.ndarray
    umbral: float

    def contiene(self, xy, base):
        return (((xy >= self.minimo) & (xy <= self.maximo)).all(axis=-1)
                & (self.plano.altura(xy) >= base.altura(xy) + self.umbral))


@dataclass(frozen=True)
class Superficie:
    base: Plano
    tramos: tuple = ()

    def altura(self, xy):
        z = self.base.altura(xy)
        for tramo in self.tramos:
            z = np.where(tramo.contiene(xy, self.base), tramo.plano.altura(xy), z)
        return z


def bandas(puntos, origen, tolerancia):
    """Acota el crecimiento con la distancia para preservar los escalones bajos."""
    distancia_xy = np.hypot(*(puntos[:, :2] - origen[:2]).T)
    return np.minimum(0.058, tolerancia * (0.70 + 0.12 * distancia_xy))


def indices_xy(xy, celda):
    celdas = np.floor(xy / celda).astype(np.int64)
    celdas -= celdas.min(axis=0)
    ix, iy = celdas.T
    return ix + (int(ix.max()) + 1) * iy


def refinar(muestra, apoyan, pesos, origen, vertical, altura_camara, margen_altura):
    grupo, peso = muestra[apoyan], pesos[apoyan]
    centro = np.average(grupo, axis=0, weights=peso)
    centrados = grupo - centro
    covarianza = (centrados.T * peso) @ centrados / peso.sum()
    valores, vectores = np.linalg.eigh(covarianza)
    normal = vectores[:, 0] * np.sign(vectores[2, 0])
    if normal[2] < vertical or valores[1] < 0.022:
        return None
    holgura = -float(normal @ centro / normal[2])
    if abs(holgura - altura_camara) < margen_altura:
        return Plano(normal, centro + origen)
    return None


def ajustar_plano(puntos, origen, tolerancia, pendiente, altura_camara=1.65, anterior=None,
                  margen_altura=0.34):
    if len(puntos) < 45:
        return None
    rng = np.random.default_rng(17)
    muestra = puntos[rng.choice(len(puntos), min(len(puntos), 1280), replace=False)] - origen
    margen = bandas(muestra, np.zeros(3), tolerancia)
    indice = indices_xy(muestra[:, :2], 0.16)
    densidad = np.bincount(indice)
    # Una columna vertical puede producir muchos retornos en el mismo XY.
    distancia = np.hypot(*muestra[:, :2].T)
    pesos = 1 / (np.sqrt(densidad[indice]) * (0.7 + 0.38 * distancia))
    vertical = cos(radians(pendiente))
    if anterior is not None:
        residuos = abs(anterior.distancia(muestra + origen))
        coinciden = residuos <= margen
        masa = pesos[coinciden].sum()
        if masa >= 0.53 * pesos.sum() and np.count_nonzero(coinciden) >= 45:
            actual = refinar(muestra, coinciden, pesos, origen, vertical, altura_camara, margen_altura)
            if (actual is not None and np.linalg.norm(actual.normal - anterior.normal) <= 0.062
                    and abs(actual.altura(origen[:2]) - anterior.altura(origen[:2])) <= 0.036):
                return actual

    indices = rng.choice(len(muestra), size=(96, 3), p=pesos / pesos.sum())
    a, b, c = muestra[indices].transpose(1, 0, 2)
    normales = np.cross(b - a, c - a)
    normas = np.linalg.norm(normales, axis=1)
    buenas = (normas > 1e-6) & (abs(normales[:, 2]) >= vertical * normas)
    normales = normales[buenas] / normas[buenas, None]
    normales *= np.sign(normales[:, 2:3])
    alturas = np.einsum('ij,ij->i', normales, a[buenas])
    if anterior is not None:
        normales = np.vstack((normales, anterior.normal))
        alturas = np.append(alturas, anterior.normal @ (anterior.punto - origen))
    if not len(normales):
        return None

    holguras = -alturas / normales[:, 2]
    candidatas = abs(holguras - altura_camara) < margen_altura
    normales, alturas, holguras = normales[candidatas], alturas[candidatas], holguras[candidatas]
    if not len(normales):
        return None

    residuos = np.einsum('ij,kj->ik', muestra, normales) - alturas
    apoyos = abs(residuos) <= margen[:, None]
    votos = apoyos.sum(axis=0)
    peso = 1 - 0.45 * (abs(holguras - altura_camara) / margen_altura)
    if anterior is not None:
        esperada = float(origen[2] - anterior.altura(origen[:2]))
        similitud = np.maximum(0, 1 - abs(holguras - esperada) / 0.20)
        peso *= 1 + 0.30 * similitud
    minimo = max(26, len(muestra) * 0.065)
    # La cercanía al plano pesa más que reunir puntos en todo el espesor.
    residuo_normalizado = residuos / margen[:, None]
    afinidad = np.maximum(0, 1 - residuo_normalizado**2)
    cobertura = np.einsum('ij,i->j', afinidad, pesos)
    orden = np.argsort(-cobertura * peso, kind='stable')
    for i in orden[:16]:
        if votos[i] >= minimo:
            plano = refinar(muestra, apoyos[:, i], pesos, origen, vertical, altura_camara,
                            margen_altura)
            if plano is not None:
                return plano
    return None


def estabilizar(actual, anterior, origen):
    if anterior is None:
        return actual
    xy = origen[:2]
    ultima = float(anterior.altura(xy))
    nueva = float(actual.altura(xy))
    if abs(ultima - nueva) > 0.07 or actual.normal @ anterior.normal < cos(radians(5)):
        return actual
    normal = 0.6 * anterior.normal + 0.4 * actual.normal
    normal /= np.linalg.norm(normal)
    return Plano(normal, np.r_[xy, 0.6 * ultima + 0.4 * nueva])


def extender_relieve(puntos, origen, base, cerca, espesores, tolerancia, pendiente, altura_camara):
    """Habilita un plano inclinado cuando se observa su unión con el suelo inferior."""
    alzado = puntos[:, 2] - base.altura(puntos[:, :2])
    posibles = (alzado > 0.018) & (alzado < 0.65)
    candidatos = puntos[posibles]
    if len(candidatos) < 95 or np.count_nonzero(cerca) < 40:
        return ()
    # Aparta columnas con una dispersión vertical propia de pared o canto.
    columnas = indices_xy(candidatos[:, :2] - origen[:2], 0.14)
    bajas = np.full(int(columnas.max()) + 1, np.inf)
    altas = np.full_like(bajas, -np.inf)
    np.minimum.at(bajas, columnas, candidatos[:, 2])
    np.maximum.at(altas, columnas, candidatos[:, 2])
    candidatos = candidatos[(altas - bajas)[columnas] < 0.078]
    rampa = ajustar_plano(candidatos, origen, tolerancia, pendiente, altura_camara, margen_altura=0.49)
    if rampa is None or rampa.normal @ base.normal > cos(radians(3.5)):
        return ()

    apoyos = posibles & (abs(rampa.distancia(puntos)) <= espesores)
    apoyo = puntos[apoyos]
    if len(apoyo) < 95 or np.count_nonzero(apoyos & (alzado < 0.065)) < 12:
        return ()
    # Una mesa elevada o un plano extrapolado carecen de contacto observado.
    union = puntos[cerca & (abs(rampa.distancia(puntos)) < 0.034), :2]
    if len(union) < 12 or np.count_nonzero(apoyos & (alzado > 0.09)) < 22:
        return ()
    contacto = apoyo[alzado[apoyos] < 0.065, :2]
    xy = apoyo[:, :2]
    cerca_union = np.maximum(contacto.min(axis=0) - 0.16, union.min(axis=0))
    lejos_union = np.minimum(contacto.max(axis=0) + 0.16, union.max(axis=0))
    if np.any(cerca_union > lejos_union):
        return ()
    tramo = TramoSuelo(rampa, xy.min(axis=0) - 0.08, xy.max(axis=0) + 0.08, 0.012)
    # El descanso horizontal se admite únicamente a la cota del extremo observado.
    gradiente = -rampa.normal[:2] / rampa.normal[2] + base.normal[:2] / base.normal[2]
    direccion = gradiente / np.linalg.norm(gradiente)
    eje_lado = np.array([-direccion[1], direccion[0]])
    elevada = xy[alzado[apoyos] > 0.075]
    ancho = np.diff(np.percentile(elevada @ eje_lado, [10, 90]))[0]
    largo = np.diff(np.percentile(elevada @ direccion, [10, 90]))[0]
    if ancho < 0.34 or largo < 0.24:
        return ()
    eje = xy @ direccion
    extremo = np.percentile(eje, 99)
    cota = float(np.median(apoyo[eje >= extremo - 0.11, 2]))
    xy_todos = puntos[:, :2]
    eje_todos = np.einsum('ij,j->i', xy_todos, direccion)
    lado = xy @ eje_lado
    lado_todos = xy_todos @ eje_lado
    descanso = ((eje_todos >= extremo - 0.12) & (eje_todos <= extremo + 2.2)
                & (lado.min() - 0.04 <= lado_todos) & (lado_todos <= lado.max() + 0.04)
                & (abs(puntos[:, 2] - cota) < min(0.028, tolerancia)))
    extension = puntos[descanso]
    if (len(extension) >= 80 and np.count_nonzero(descanso & (eje_todos <= extremo + 0.15)) >= 12
            and np.count_nonzero(descanso & (eje_todos >= extremo + 0.27)) >= 28):
        plano = Plano(np.array([0., 0., 1.]), np.median(extension, axis=0))
        return tramo, TramoSuelo(plano, extension[:, :2].min(axis=0) - 0.04,
                                 extension[:, :2].max(axis=0) + 0.04, 0.06)
    return (tramo,)


def segmentar(puntos, rgb, origen, tolerancia, pendiente, filtro_verde, anterior=None,
              altura_camara=1.65, exigir_cesped=False):
    clases = np.full(len(puntos), DESCONOCIDO, dtype=np.uint32)
    previa = anterior.base if anterior is not None else None
    base = ajustar_plano(puntos, origen, tolerancia, pendiente, altura_camara, previa)
    if base is None:
        return clases, None

    base = estabilizar(base, previa, origen)
    espesores = bandas(puntos, origen, tolerancia)
    verde = np.zeros(len(puntos), dtype=bool)
    if (filtro_verde or exigir_cesped) and rgb is not None:
        r, g, b = rgb.astype(np.int16).T
        verde = (g - np.maximum(r, b)) > np.maximum(14, 0.1 * g)
    en_plano = abs(base.distancia(puntos)) <= espesores
    if exigir_cesped and (np.count_nonzero(en_plano & verde) < 40):
        clases[verde] = OBSTACULO
        return clases, None
    cerca = en_plano & ~verde
    sin_verde = ~verde if verde.any() else slice(None)
    tramos = extender_relieve(puntos[sin_verde], origen, base, cerca[sin_verde], espesores[sin_verde],
                              tolerancia, pendiente, altura_camara)
    piso = Superficie(base, tramos)
    residuo = puntos[:, 2] - piso.altura(puntos[:, :2])
    suelo = (abs(residuo) <= espesores) & ~verde
    # Los errores aislados dentro de la banda ambigua aportan cero evidencia.
    sobre = (residuo >= np.maximum(0.038, espesores * 1.36)) & (residuo <= 1.8)
    bajo = residuo <= -np.maximum(0.065, espesores * 2)
    indicios = (sobre | bajo | verde)
    if indicios.any():
        inversos = indices_xy(puntos[:, :2] - origen[:2], 0.09)
        votos = np.bincount(inversos[indicios], minlength=int(inversos.max()) + 1)
        libres = np.bincount(inversos[suelo], minlength=len(votos))
        altos = np.bincount(inversos[sobre & (residuo >= 0.12)], minlength=len(votos))
        ocupadas = ((votos >= 3) & (votos >= 0.22 * libres)) | (altos >= 2)
        clases[indicios & ocupadas[inversos]] = OBSTACULO
        # Los impactos bajos al pie de una pared pueden coincidir con el suelo.
        suelo &= ~((altos >= 2)[inversos])
    clases[suelo] = SUELO
    clases[verde] = OBSTACULO
    return clases, piso
