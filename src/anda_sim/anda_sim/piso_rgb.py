"""Estima un corredor visible a partir de una muestra del piso en la imagen."""

from math import cos, radians, sin, tan

import cv2
import numpy as np

from .corredor import CELDA, GROSOR, PASO_FILAS, tramos
from .geometria import COLOR_MARCA
from .proyeccion import PlanoImagen


def recuadro(ancho, alto):
    """Región que el usuario debe llenar con piso al tomar la referencia."""
    return ancho * 43 // 100, alto * 81 // 100, ancho * 57 // 100, alto * 94 // 100


def referencia_piso(imagen, piso=None):
    if piso is None:
        x0, y0, x1, y1 = recuadro(imagen.shape[1], imagen.shape[0])
        muestra = cv2.cvtColor(imagen[y0:y1, x0:x1], cv2.COLOR_RGB2YCrCb).reshape(-1, 3)
    else:
        reducida = cv2.cvtColor(imagen[::4, ::4], cv2.COLOR_RGB2YCrCb)
        muestra = reducida[piso[::4, ::4] != 0]
    neutros = (muestra[:, 0] >= 22) & (abs(muestra[:, 1:].astype(int) - 128) <= 18).all(axis=1)
    if neutros.sum() < 24 or neutros.mean() < 0.75:
        raise ValueError('Apunta a piso blanco con juntas visibles y suficiente luz.')
    return tuple(np.median(muestra[neutros, 1:], axis=0))


def compatibles(imagen, referencia):
    inferior = (22.0, *(float(max(110, valor - 15)) for valor in referencia))
    superior = (255.0, *(float(min(146, valor + 15)) for valor in referencia))
    return cv2.inRange(cv2.cvtColor(imagen, cv2.COLOR_RGB2YCrCb), inferior, superior)


def sin_oclusiones(gris, candidata):
    """Excluye objetos claros u oscuros que contrastan con su entorno inmediato."""
    radio = max(2, round(gris.shape[1] * 0.025))
    entorno = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * radio + 1,) * 2)
    suave = cv2.GaussianBlur(gris, (5, 5), 0)
    oscuros = cv2.morphologyEx(suave, cv2.MORPH_BLACKHAT, entorno)
    claros = cv2.morphologyEx(suave, cv2.MORPH_TOPHAT, entorno)
    oclusion = np.uint8((gris < 52) | (oscuros >= 38) | (claros >= 38)) * 255
    margen = max(1, round(gris.shape[1] * 0.006))
    oclusion = cv2.dilate(oclusion, np.ones((2 * margen + 1,) * 2, np.uint8))
    return cv2.bitwise_and(candidata, cv2.bitwise_not(oclusion))


TONO_MARCA = (np.arange(256)[:, None, None] * 0.25
              + np.asarray(COLOR_MARCA)[None, None, :] * 0.75).astype(np.uint8)


def dibujar(imagen, mascara, contornos, *, segmento_unico=False):
    alto, ancho = mascara.shape
    marcas = np.zeros_like(mascara, dtype=np.uint8)
    cantidad = 0
    for contorno in contornos:
        # Acota las coordenadas antes de convertir al formato fijo de OpenCV.
        vertices = np.rint(np.clip(contorno, -16384, 16384) * 16).astype(np.int32)
        x, y, w, h = cv2.boundingRect(np.floor_divide(vertices, 16))
        x0, y0 = max(0, x), max(0, y)
        x1, y1 = min(ancho, x + w + 1), min(alto, y + h + 1)
        if x0 >= x1 or y0 >= y1:
            continue
        zona = np.zeros((y1 - y0, x1 - x0), dtype=np.uint8)
        cv2.fillConvexPoly(zona, vertices - np.array([x0, y0], dtype=np.int32) * 16,
                           255, shift=4)
        zona[~mascara[y0:y1, x0:x1]] = 0
        if cv2.countNonZero(zona) < 12:
            continue
        if segmento_unico:
            total, etiquetas, estadisticas, _ = cv2.connectedComponentsWithStats(zona)
            if total > 2:
                principal = 1 + np.argmax(estadisticas[1:, cv2.CC_STAT_AREA])
                if estadisticas[principal, cv2.CC_STAT_AREA] < 12:
                    continue
                zona[etiquetas != principal] = 0
        marcas[y0:y1, x0:x1] |= zona
        cantidad += 1
    if not cantidad:
        return imagen, 0
    marcada = imagen.copy()
    cv2.copyTo(cv2.LUT(imagen, TONO_MARCA), marcas, marcada)
    return marcada, cantidad


class PisoRGB:
    def __init__(self, ancho, alto, altura, inclinacion, fov):
        focal = (ancho - 1) / (2 * tan(radians(fov) / 2))
        self.plano = PlanoImagen(ancho, alto, focal, focal)
        u, v = self.plano.tangentes()
        angulo = radians(inclinacion)
        hacia_abajo = sin(angulo) + v * cos(angulo)
        escala = altura / np.where(hacia_abajo > 1e-6, hacia_abajo, np.inf)
        self.avance = escala * (cos(angulo) - v * sin(angulo))
        self.lateral = escala * u
        self.region = (self.avance >= 0.35) & (self.avance <= 4.0)
        self.centro = ancho // 2
        self.recuadro = recuadro(ancho, alto)
        separacion = CELDA * PASO_FILAS
        self.franjas = [
            self.region & (abs(self.avance - distancia) <= GROSOR / 2)
            & (abs(self.lateral) <= 0.55)
            for distancia in np.arange(separacion, 4.01, separacion)
        ]

    def preparar(self, imagen, referencia, *, generar_contornos=True):
        mascara = np.zeros(imagen.shape[:2], dtype=bool)
        if referencia is None:
            return mascara, []

        gris = cv2.cvtColor(imagen, cv2.COLOR_RGB2GRAY)
        candidata = self.region & (sin_oclusiones(gris, compatibles(imagen, referencia)) != 0)
        x0, y0, x1, y1 = self.recuadro
        if candidata[y0:y1, x0:x1].mean() < 0.75:
            return mascara, []

        # Recorre franjas contiguas desde la muestra. Una interrupción en la
        # parte central termina el corredor aunque detrás se vea el mismo color.
        fila_inicial = (y0 + y1) // 2
        anterior = (x0, x1)
        minimo = max(6, (x1 - x0) // 3)
        for filas in (range(fila_inicial, -1, -1),
                      range(fila_inicial + 1, len(mascara))):
            inicio, fin = anterior
            for fila in filas:
                opciones = [
                    (a, b) for a, b in tramos(candidata[fila])
                    if min(fin, b) - max(inicio, a) >= minimo
                ]
                if not opciones:
                    break
                inicio, fin = min(opciones, key=lambda tramo:
                                  abs(sum(tramo) / 2 - self.centro))
                mascara[fila, inicio:fin] = True

        contornos = []
        if not generar_contornos:
            return mascara, contornos
        for franja in self.franjas:
            filas = franja.any(axis=1)
            if not filas.any():
                continue
            columnas = mascara[filas].all(axis=0) & franja[filas].any(axis=0)
            opciones = [(a, b) for a, b in tramos(columnas) if b - a >= minimo]
            if not opciones:
                continue
            inicio, fin = min(opciones, key=lambda tramo: abs(sum(tramo) / 2 - self.centro))
            zona = franja[:, inicio:fin] & mascara[:, inicio:fin]
            y, x = zona.nonzero()
            if len(y) >= 12:
                pixeles = np.column_stack((x + inicio, y)).astype(np.int32)
                contornos.append(cv2.convexHull(pixeles).reshape(-1, 2))
        return mascara, contornos

    def procesar(self, imagen, referencia):
        mascara, contornos = self.preparar(imagen, referencia)
        marcada, cantidad = dibujar(imagen, mascara, contornos)
        return marcada, mascara, cantidad
