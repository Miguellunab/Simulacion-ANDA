"""Reconoce y recorre una franja continua de piso observado."""

import numpy as np

from .geometria import SUELO


CELDA = 0.16
GROSOR = 0.055
MARGEN = GROSOR / 2
FILAS = 32
COLUMNAS = 40
EJE = COLUMNAS // 2
PASO_FILAS = 4
FONDO_MINIMO = 1.28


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


def trazar(puntos, clases, origen, frente):
    """Sigue un corredor continuo en una rejilla alineada con la mirada."""
    norma = np.linalg.norm(frente[:2])
    es_suelo = clases == SUELO
    if norma < 1e-6 or np.count_nonzero(es_suelo) < 12:
        return []

    avance = frente[:2] / norma
    lateral = np.array([-avance[1], avance[0]])
    local = np.einsum('ij,jk->ik', puntos[:, :2] - origen[:2],
                      np.stack((avance, lateral), axis=1))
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
        if (fila + 1) % PASO_FILAS:
            continue

        seguros = [(a + inicio, b + inicio) for a, b in tramos(dibujables[fila, inicio:fin])
                   if b - a >= 2]
        if not seguros:
            continue
        bajo, alto = min(seguros, key=lambda tramo: distancia_al_tramo(tramo, centro))
        distancia = (fila + 0.5) * CELDA
        mitad = min(1.60, 0.74 + 0.40 * distancia)
        medio = (np.clip(centro, bajo, alto) - EJE) * CELDA
        inicio_m = max((bajo - EJE) * CELDA + MARGEN, medio - mitad)
        fin_m = min((alto - EJE) * CELDA - MARGEN, medio + mitad)
        posicion = origen[:2] + distancia * avance
        extremos.extend((*(posicion + ancho * lateral), nivel) for ancho in (inicio_m, fin_m))
    return extremos if fondo >= FONDO_MINIMO else []
