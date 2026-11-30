"""Extiende las marcas por el piso visible y las conserva en odometría."""

from collections import defaultdict
from dataclasses import dataclass
from math import ceil

import cv2
import numpy as np

from .anclaje_visual import contornos_visibles
from .corredor import CELDA, GROSOR, PASO_FILAS, distancia_al_tramo, tramos
from .piso_rgb import dibujar


PASO = CELDA * PASO_FILAS
RESOLUCION = CELDA / 4
ALCANCE = 4.0
EJE = 40
TAMANO = (2 * EJE + 1, round(ALCANCE / RESOLUCION) + 1)
MARGEN = round(0.10 / RESOLUCION)
RADIO_MARCA = ceil(GROSOR / (2 * RESOLUCION))
TAMANO_SECTOR = 2.56
CIERRE = np.ones((3, 3), dtype=np.uint8)


@dataclass(frozen=True)
class Marca:
    contorno: np.ndarray
    centro: np.ndarray
    rumbo: np.ndarray


def corredor_visible(muestra):
    # El cierre conecta juntas estrechas. Solo los píxeles observados se
    # exportan como piso y se usan para elegir la anchura de una marca.
    conectable = cv2.morphologyEx(muestra, cv2.MORPH_CLOSE, CIERRE)
    corredor = np.zeros_like(muestra)
    centros = np.full(len(muestra), np.nan)
    anterior = None
    centro = float(EJE)
    inicio = round(0.35 / RESOLUCION)
    for fila in range(inicio, len(muestra)):
        opciones = [(a, b) for a, b in tramos(conectable[fila] != 0) if b - a >= 8]
        if anterior is None:
            opciones = [t for t in opciones if distancia_al_tramo(t, centro) <= 6]
        else:
            a, b = anterior
            opciones = [t for t in opciones if min(b, t[1]) - max(a, t[0]) >= 2]
        if not opciones:
            if anterior is not None or fila * RESOLUCION > 2.2:
                break
            continue
        a, b = min(opciones, key=lambda t: distancia_al_tramo(t, centro))
        centro = float(np.clip(centro, a, b - 1))
        corredor[fila, a:b] = muestra[fila, a:b]
        centros[fila] = centro
        anterior = a, b
    return corredor, centros


def muestrear_corredor(candidata, piso_a_imagen, posicion, rumbo):
    rumbo = np.asarray(rumbo)
    lateral = np.array([-rumbo[1], rumbo[0]])
    origen = posicion - EJE * RESOLUCION * lateral
    rejilla_a_piso = np.vstack((np.column_stack((RESOLUCION * lateral,
                                                 RESOLUCION * rumbo, origen)),
                                [0., 0., 1.]))
    rejilla_a_imagen = piso_a_imagen @ rejilla_a_piso
    muestra = cv2.warpPerspective(candidata, rejilla_a_imagen, TAMANO,
                                  flags=cv2.INTER_NEAREST | cv2.WARP_INVERSE_MAP)
    filas, columnas = np.ogrid[:TAMANO[1], :TAMANO[0]]
    a, b, c = rejilla_a_imagen[2]
    muestra[a * columnas + b * filas + c <= 0] = 0
    piso, centros = corredor_visible(muestra)
    observado = cv2.warpPerspective(piso, rejilla_a_imagen, candidata.shape[::-1],
                                     flags=cv2.INTER_NEAREST)
    return piso, centros, cv2.bitwise_and(observado, candidata)


class MapaMarcas:
    def __init__(self, piso_desde_imagen, contornos):
        self.imagen_desde_piso = np.linalg.inv(piso_desde_imagen)
        self.sectores = defaultdict(list)
        self.cantidad = 0
        self.posicion = np.zeros(2)
        for contorno in contornos_visibles(contornos, piso_desde_imagen):
            self.agregar(contorno, np.array([1., 0.]))

    def agregar(self, contorno, rumbo):
        centro = (contorno.min(axis=0) + contorno.max(axis=0)) / 2
        sector = tuple(np.floor(centro / TAMANO_SECTOR).astype(int))
        self.sectores[sector].append(Marca(contorno, centro, rumbo))
        self.cantidad += 1

    def cercanas(self):
        inicio = np.floor((self.posicion - (ALCANCE + 1.5)) / TAMANO_SECTOR).astype(int)
        fin = np.floor((self.posicion + (ALCANCE + 1.5)) / TAMANO_SECTOR).astype(int)
        for x in range(inicio[0], fin[0] + 1):
            for y in range(inicio[1], fin[1] + 1):
                yield from self.sectores.get((x, y), ())

    def ampliar(self, candidata, matriz, pose):
        self.posicion = pose.posicion[:2]
        frente = pose.rotacion[:2, 2]
        norma = np.linalg.norm(frente)
        if norma < 0.15:
            return np.zeros_like(candidata)
        rumbo = frente / norma
        cercanas = list(self.cercanas())
        lateral = np.array([-rumbo[1], rumbo[0]])
        alineadas = [m for m in cercanas
                     if abs(m.rumbo @ rumbo) >= 0.94
                     and abs((m.centro - self.posicion) @ lateral) <= 0.6
                     and np.linalg.norm(m.centro - self.posicion) <= ALCANCE]
        fase = 0.0
        if alineadas:
            guia = min(alineadas, key=lambda m: np.linalg.norm(m.centro - self.posicion))
            rumbo = guia.rumbo * np.sign(guia.rumbo @ rumbo)
            lateral = np.array([-rumbo[1], rumbo[0]])
            fase = ((guia.centro - self.posicion) @ rumbo) % PASO

        piso, centros, observado = muestrear_corredor(
            candidata, matriz @ self.imagen_desde_piso, self.posicion, rumbo)
        for distancia in np.arange(fase, ALCANCE, PASO):
            fila = round(distancia / RESOLUCION)
            if fila < MARGEN or fila + MARGEN >= len(piso) or not np.isfinite(centros[fila]):
                continue
            eje_local = round(centros[fila])
            zona = piso[fila - MARGEN:fila + MARGEN + 1] != 0
            columnas_libres = zona.mean(axis=0) >= 0.8
            columnas_libres &= zona[MARGEN - RADIO_MARCA:MARGEN + RADIO_MARCA + 1].all(axis=0)
            ancho = round(0.55 / RESOLUCION)
            opciones = [(max(a, eje_local - ancho), min(b, eje_local + ancho + 1))
                        for a, b in tramos(columnas_libres)]
            opciones = [t for t in opciones if t[1] - t[0] >= 8
                        and distancia_al_tramo(t, eje_local) <= 6]
            if not opciones:
                continue
            a, b = min(opciones, key=lambda t: distancia_al_tramo(t, eje_local))
            bajo, alto = (a - EJE) * RESOLUCION, (b - 1 - EJE) * RESOLUCION
            centro = self.posicion + distancia * rumbo
            medio = centro + (bajo + alto) / 2 * lateral
            if any(np.linalg.norm(m.centro - medio) < PASO * 0.78 for m in cercanas):
                continue
            mitad = GROSOR / 2 * rumbo
            extremo_a, extremo_b = centro + bajo * lateral, centro + alto * lateral
            self.agregar(np.array([extremo_a - mitad, extremo_b - mitad,
                                   extremo_b + mitad, extremo_a + mitad]), rumbo)
        return observado

    def dibujar(self, imagen, candidata, matriz):
        contornos = (marca.contorno for marca in self.cercanas())
        return dibujar(imagen, candidata != 0,
                       contornos_visibles(contornos, matriz @ self.imagen_desde_piso))
