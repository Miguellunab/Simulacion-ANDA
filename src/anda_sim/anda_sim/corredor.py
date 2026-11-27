"""Recorre una franja continua de piso observado."""

from dataclasses import dataclass

import numpy as np

from .geometria import OBSTACULO, SUELO


CELDA = 0.16
GROSOR = 0.067
FILAS = 32
COLUMNAS = 40
EJE = COLUMNAS // 2
PASO_FILAS = 4
FONDO_MINIMO = 1.28


@dataclass(frozen=True)
class Estilo:
    grosor: float = GROSOR
    longitud: float = 3.2
    separacion: float = PASO_FILAS * CELDA
    cantidad: int = 8

    @property
    def margen(self):
        return self.grosor / 2


def tramos(celdas):
    return np.flatnonzero(np.diff(np.r_[False, celdas, False])).reshape(-1, 2)


def distancia_al_tramo(tramo, centro):
    inicio, fin = tramo
    return max(inicio - centro, centro - fin, 0)


def rejilla(local, piso_nivelado):
    celdas = np.floor(local / CELDA).astype(int) + [0, EJE]
    dentro = ((celdas >= 0) & (celdas < [FILAS, COLUMNAS])).all(axis=1)
    observaciones = np.zeros((FILAS, COLUMNAS), dtype=int)
    np.add.at(observaciones, tuple(celdas[dentro & piso_nivelado].T), 1)
    bloqueadas = np.zeros_like(observaciones, dtype=bool)
    bloqueadas[tuple(celdas[dentro & ~piso_nivelado].T)] = True
    return (observaciones >= 3) & ~bloqueadas, bloqueadas


def rejilla_observada(local, clases):
    celdas = np.floor(local / CELDA).astype(int) + [0, EJE]
    dentro = ((celdas >= 0) & (celdas < [FILAS, COLUMNAS])).all(axis=1)
    indices = celdas[:, 0] * COLUMNAS + celdas[:, 1]
    apoyo = np.bincount(indices[dentro & (clases == SUELO)],
                        minlength=FILAS * COLUMNAS).reshape(FILAS, COLUMNAS)
    impactos = np.bincount(indices[dentro & (clases == OBSTACULO)],
                           minlength=FILAS * COLUMNAS).reshape(FILAS, COLUMNAS)
    # La segmentación ya exige coherencia espacial para etiquetar impactos
    # geométricos. Un indicio confirmado no se diluye con el número de puntos de piso.
    ocupadas = impactos > 0
    libres = apoyo >= 2
    vecinas = np.pad(libres, ((1, 1), (0, 0)))
    libres |= (apoyo == 1) & vecinas[:-2] & vecinas[2:]
    return libres & ~ocupadas, ocupadas


def elegir_trayecto(libres, ocupadas, alturas, comienzo):
    """Busca la ruta continua más larga sobre centros con ancho de paso."""
    centro_fila, centro_lateral = comienzo / CELDA + [0, EJE]
    centros = np.lib.stride_tricks.sliding_window_view(
        np.pad(libres, ((0, 0), (1, 1))), 3, axis=1).all(axis=2)
    saltos = abs(np.diff(alturas, axis=1)) > 0.05
    centros[:, 1:-1] &= ~(saltos[:, :-1] | saltos[:, 1:])
    costes = np.full(COLUMNAS, np.inf)
    padres = np.full((FILAS, COLUMNAS), -1, dtype=int)
    columnas = np.arange(COLUMNAS)
    ultima = fin = None
    for fila in range(max(0, int(centro_fila)), FILAS):
        if ultima is None:
            proximos = abs(columnas + 0.5 - centro_lateral) <= 1.6
            costes = np.where(centros[fila] & proximos, abs(columnas + 0.5 - centro_lateral),
                              np.inf)
            if not np.isfinite(costes).any():
                centrales = abs(columnas + 0.5 - centro_lateral) <= 0.95
                if ocupadas[fila, centrales].any() or fila - centro_fila > 17:
                    break
                continue
        else:
            relleno = np.pad(costes, 1, constant_values=np.inf)
            opciones = np.stack((relleno[1:-1], relleno[:-2] + 0.65, relleno[2:] + 0.65))
            previa = np.pad(alturas[fila - 1], 1, constant_values=np.inf)
            alturas_previas = np.stack((previa[1:-1], previa[:-2], previa[2:]))
            opciones[abs(alturas_previas - alturas[fila]) > 0.055] = np.inf
            elegido = opciones.argmin(axis=0)
            padres[fila] = columnas + np.array([0, -1, 1])[elegido]
            preferencia = 0.07 * abs(columnas + 0.5 - centro_lateral)
            costes = np.where(centros[fila], opciones[elegido, columnas] + preferencia, np.inf)
            if not np.isfinite(costes).any():
                break
        ultima, fin = fila, int(costes.argmin())
    if ultima is None:
        return []
    camino = []
    for fila in range(ultima, -1, -1):
        camino.append((fila, fin))
        fin = padres[fila, fin]
        if fin < 0:
            break
    return camino[::-1]


def trazar_observado(local, clases, origen, avance, lateral, estilo, plano, inicio, ruta):
    libres, ocupadas = rejilla_observada(local, clases)
    inicio_local = (inicio[:2] - origen[:2]) @ np.column_stack((avance, lateral))
    x, y = np.indices((FILAS, COLUMNAS))
    xy = origen[:2] + (x[..., None] + 0.5) * CELDA * avance
    xy += (y[..., None] + 0.5 - EJE) * CELDA * lateral
    alturas = plano.altura(xy)
    camino = elegir_trayecto(libres, ocupadas, alturas, inicio_local)
    if len(camino) < 3:
        return []
    if ruta is not None:
        ruta.extend(origen[:2] + (fila + 0.5) * CELDA * avance
                    + (col + 0.5 - EJE) * CELDA * lateral for fila, col in camino)

    distancias = np.arange(estilo.separacion - CELDA / 2, FILAS * CELDA, estilo.separacion)
    filas = {int(d / CELDA + 1e-8): d for d in distancias if d > inicio_local[0]}
    extremos = []
    for fila, columna in camino:
        distancia = filas.get(fila)
        if distancia is None or len(extremos) >= 2 * estilo.cantidad:
            continue
        offset = distancia - fila * CELDA
        seguras = libres[fila].copy()
        margen = estilo.margen + 0.051
        if offset < margen and fila > 0:
            seguras &= libres[fila - 1]
        if CELDA - offset < margen and fila + 1 < FILAS:
            seguras &= libres[fila + 1]
        tramo = next(((a, b) for a, b in tramos(seguras) if a <= columna < b), None)
        if tramo is None:
            continue
        bajo, alto = tramo
        saltos = np.flatnonzero(abs(np.diff(alturas[fila, bajo:alto])) > 0.05) + bajo + 1
        bajo = max((c for c in saltos if c <= columna), default=bajo)
        alto = min((c for c in saltos if c > columna), default=alto)
        mitad = min(estilo.longitud / 2, 0.74 + 0.40 * distancia)
        medio = (columna + 0.5 - EJE) * CELDA
        margen_bajo = margen + (0.035 if bajo > 0 and ocupadas[fila, bajo - 1] else 0.0)
        margen_alto = margen + (0.035 if alto < COLUMNAS and ocupadas[fila, alto] else 0.0)
        a = max((bajo - EJE) * CELDA + margen_bajo, medio - mitad)
        b = min((alto - EJE) * CELDA - margen_alto, medio + mitad)
        if b - a < 0.12:
            continue
        xy = origen[:2] + distancia * avance + np.array([a, b])[:, None] * lateral
        extremos.extend((*punto, float(z)) for punto, z in zip(xy, plano.altura(xy)))
    return extremos


def trazar(puntos, clases, origen, frente, estilo=Estilo(), plano=None, inicio=None, ruta=None):
    """Sigue un corredor continuo en una rejilla alineada con la mirada."""
    norma = np.linalg.norm(frente[:2])
    es_suelo = clases == SUELO
    if norma < 1e-6 or np.count_nonzero(es_suelo) < 12:
        return []

    avance = frente[:2] / norma
    lateral = np.array([-avance[1], avance[0]])
    local = np.einsum('ij,jk->ik', puntos[:, :2] - origen[:2],
                      np.stack((avance, lateral), axis=1))
    if plano is not None:
        return trazar_observado(local, clases, origen, avance, lateral, estilo, plano,
                                origen if inicio is None else inicio, ruta)
    nivel = np.median(puntos[es_suelo, 2])
    piso_nivelado = es_suelo & (np.abs(puntos[:, 2] - nivel) <= 0.035)
    permitidas, bloqueadas = rejilla(local, piso_nivelado)
    # Una celda del borde puede contener piso solo en parte. Para dibujar se
    # exige también evidencia alrededor, incluso delante y detrás de la marca.
    vecindad = np.lib.stride_tricks.sliding_window_view(np.pad(permitidas, 1), (3, 3))
    dibujables = vecindad.all(axis=(-1, -2))

    extremos = []
    anterior = None
    centro = float(EJE)
    fondo = 0.0
    distancias = np.arange(estilo.separacion - CELDA / 2, FILAS * CELDA, estilo.separacion)
    filas_de_marca = {int(d / CELDA + 1e-8): d for d in distancias}
    for fila, celdas_libres in enumerate(permitidas):
        opciones = [(inicio, fin) for inicio, fin in tramos(celdas_libres) if fin - inicio >= 3]
        if anterior is None:
            # El primer tramo se busca cerca del eje, tras el ángulo muerto de la cámara.
            opciones = [tramo for tramo in opciones if distancia_al_tramo(tramo, centro) < 1]
        else:
            # Cada fila comparte al menos una celda lateral con el tramo anterior.
            opciones = [(inicio, fin) for inicio, fin in opciones
                        if inicio < anterior[1] and fin > anterior[0]]
        if not opciones:
            if anterior is not None or bloqueadas[fila, EJE - 1:EJE + 1].any():
                break
            continue
        inicio, fin = min(opciones, key=lambda tramo: distancia_al_tramo(tramo, centro))
        centro = float(np.clip(centro, inicio + 0.5, fin - 0.5))
        anterior = (inicio, fin)
        fondo = (fila + 1) * CELDA
        if fila not in filas_de_marca or len(extremos) >= 2 * estilo.cantidad:
            continue

        seguros = [(a + inicio, b + inicio) for a, b in tramos(dibujables[fila, inicio:fin])
                   if b - a >= 2]
        if not seguros:
            continue
        bajo, alto = min(seguros, key=lambda tramo: distancia_al_tramo(tramo, centro))
        distancia = filas_de_marca[fila]
        mitad = min(estilo.longitud / 2, 0.74 + 0.40 * distancia)
        medio = (np.clip(centro, bajo, alto) - EJE) * CELDA
        inicio_m = max((bajo - EJE) * CELDA + estilo.margen, medio - mitad)
        fin_m = min((alto - EJE) * CELDA - estilo.margen, medio + mitad)
        if fin_m - inicio_m < 0.12:
            continue
        posicion = origen[:2] + distancia * avance
        for ancho in (inicio_m, fin_m):
            xy = posicion + ancho * lateral
            extremos.append((*xy, plano.altura(xy) if plano is not None else nivel))
    return extremos if fondo >= FONDO_MINIMO else []
