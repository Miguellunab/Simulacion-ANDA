"""Mantiene las marcas en el plano del piso observado al tomar la referencia."""

from collections import deque
from dataclasses import dataclass

import cv2
import numpy as np

from .piso_rgb import compatibles, dibujar, sin_oclusiones


MIN_PUNTOS = 10


@dataclass(frozen=True)
class Observacion:
    origen: np.ndarray
    destino: np.ndarray
    desde_inicio: np.ndarray
    continua: bool


def homografia(origen, destino):
    if len(origen) < MIN_PUNTOS:
        return None
    matriz, buenos = cv2.findHomography(origen, destino, cv2.RANSAC, 1.8,
                                        maxIters=300, confidence=0.995)
    if matriz is None or not np.isfinite(matriz).all():
        return None
    buenos = buenos.ravel().astype(bool)
    if buenos.sum() < MIN_PUNTOS or buenos.mean() < 0.60:
        return None
    for puntos in (origen, destino):
        if cv2.contourArea(cv2.convexHull(puntos[buenos])) < 150:
            return None
    escala = origen[buenos] @ matriz[2, :2] + matriz[2, 2]
    if np.median(escala) < 0:
        matriz = -matriz
        escala = -escala
    if escala.min() <= 1e-4 or np.linalg.det(matriz) <= 0:
        return None
    return matriz, buenos


def contornos_visibles(contornos, matriz):
    for contorno in contornos:
        proyectado = contorno @ matriz[:, :2].T + matriz[:, 2]
        delante = proyectado[:, 2] > 1e-6
        if delante.all():
            yield proyectado[:, :2] / proyectado[:, 2:]


class AnclajeVisual:
    def __init__(self, imagen, referencia, piso, contornos, *, clahe=False):
        if contornos is not None and not contornos:
            raise ValueError('No se ve un corredor de piso delante de la cámara.')
        self.referencia = referencia
        self.piso = piso.astype(np.uint8) * 255
        self.contornos = tuple(c.astype(np.float32) for c in (contornos or ()))
        self.tamano = (imagen.shape[1], imagen.shape[0])
        self.matriz = np.eye(3)
        self.desde_piso = np.eye(3)
        self.contraste = cv2.createCLAHE(clipLimit=1.8, tileGridSize=(8, 8)) if clahe else None
        self.anterior = self.gris_seguimiento(cv2.cvtColor(imagen, cv2.COLOR_RGB2GRAY))
        self.puntos = self.esquinas(self.anterior, self.piso)
        if (self.puntos is None or len(self.puntos) < MIN_PUNTOS
                or cv2.contourArea(cv2.convexHull(self.puntos)) < 150):
            raise ValueError('El piso necesita detalles visibles, como juntas o textura.')
        self.orb = cv2.ORB_create(nfeatures=240, edgeThreshold=13, patchSize=25,
                                  fastThreshold=12)
        self.cotejo = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True)
        self.inicial = self.crear_vista(self.anterior, self.piso)
        self.vistas = deque(maxlen=3)
        self.fotograma = 0
        self.localizado = True
        self.observacion = None

    def gris_seguimiento(self, gris):
        return self.contraste.apply(gris) if self.contraste is not None else gris

    @staticmethod
    def esquinas(gris, mascara):
        return cv2.goodFeaturesToTrack(gris, 96, 0.008, 8, mask=mascara, blockSize=5)

    def interrumpir(self):
        self.anterior = None
        self.puntos = None
        self.localizado = False
        self.observacion = None

    def seguir(self, gris, candidata):
        if self.puntos is None or len(self.puntos) < MIN_PUNTOS:
            return None
        opciones = dict(winSize=(17, 17), maxLevel=2)
        nuevos, ida, error = cv2.calcOpticalFlowPyrLK(self.anterior, gris, self.puntos,
                                                    None, **opciones)
        if nuevos is None:
            return None
        estables = ida.ravel().astype(bool) & (error.ravel() < 24)
        anteriores = self.puntos[estables]
        nuevos = nuevos[estables]
        if len(nuevos) < MIN_PUNTOS:
            return None
        vuelta, estado, _ = cv2.calcOpticalFlowPyrLK(gris, self.anterior, nuevos,
                                                    None, **opciones)
        if vuelta is None:
            return None
        validos = estado.ravel().astype(bool)
        validos &= np.linalg.norm((vuelta - anteriores).reshape(-1, 2), axis=1) < 1.1
        # Excluye puntos que ahora caen sobre una superficie de otro color.
        pixeles = np.rint(nuevos.reshape(-1, 2)).astype(int)
        x = pixeles[:, 0].clip(0, self.tamano[0] - 1)
        y = pixeles[:, 1].clip(0, self.tamano[1] - 1)
        validos &= (pixeles == np.column_stack((x, y))).all(axis=1) & (candidata[y, x] != 0)
        origen = anteriores[validos].reshape(-1, 2)
        destino = nuevos[validos].reshape(-1, 2)
        ajuste = homografia(origen, destino)
        if ajuste is None:
            return None
        paso, buenos = ajuste
        acumulada = paso @ self.matriz
        observacion = Observacion(origen[buenos], destino[buenos], self.matriz, True)
        return acumulada / np.linalg.norm(acumulada), destino[buenos, None, :], observacion

    def crear_vista(self, gris, piso):
        claves, descriptores = self.orb.detectAndCompute(gris, piso)
        if descriptores is None or len(claves) < MIN_PUNTOS:
            return None
        return np.float32([clave.pt for clave in claves]), descriptores, self.matriz.copy()

    def reconocer(self, gris, candidata, vistas):
        disponibles = [vista for vista in vistas if vista is not None]
        if not disponibles:
            return None
        claves, descriptores = self.orb.detectAndCompute(gris, candidata)
        if descriptores is None:
            return None
        puntos = np.float32([clave.pt for clave in claves])
        mejor, cantidad = None, 0
        for origen, patron, matriz in disponibles:
            pares = [par for par in self.cotejo.match(patron, descriptores)
                     if par.distance <= 56]
            if len(pares) < MIN_PUNTOS:
                continue
            origen_pares = origen[[par.queryIdx for par in pares]]
            destino_pares = puntos[[par.trainIdx for par in pares]]
            ajuste = homografia(origen_pares, destino_pares)
            if ajuste is not None and ajuste[1].sum() > cantidad:
                paso, buenos = ajuste
                observacion = Observacion(origen_pares[buenos], destino_pares[buenos], matriz, False)
                mejor, cantidad = (paso @ matriz, observacion), buenos.sum()
        return mejor

    def guardar_vista(self, gris, piso):
        if self.vistas:
            ultima = self.vistas[-1][2]
        elif self.inicial is not None:
            ultima = self.inicial[2]
        else:
            ultima = np.eye(3)
        ancho, alto = self.tamano
        puntos = np.float32([[[ancho * x, alto * y]
                             for y in (0.45, 0.80) for x in (0.25, 0.75)]])
        cambio = cv2.perspectiveTransform(puntos, self.matriz @ np.linalg.inv(ultima))
        if np.median(np.linalg.norm(cambio - puntos, axis=-1)) > 20:
            vista = self.crear_vista(gris, piso)
            if vista is not None:
                self.vistas.append(vista)

    def incorporar_piso(self, piso):
        puntos = self.esquinas(self.anterior, piso)
        if puntos is not None and len(puntos) >= MIN_PUNTOS:
            self.piso = piso
            self.desde_piso = np.linalg.inv(self.matriz)
            self.puntos = puntos

    def seguir_imagen(self, imagen):
        self.fotograma += 1
        gris = cv2.cvtColor(imagen, cv2.COLOR_RGB2GRAY)
        candidata = sin_oclusiones(gris, compatibles(imagen, self.referencia))
        gris = self.gris_seguimiento(gris)
        self.candidata = candidata
        paso = self.seguir(gris, candidata)
        matriz = None
        if paso is not None:
            matriz, puntos, observacion = paso
            # Corrige la deriva con una observación directa de la referencia
            # cuando vuelve a haber suficientes coincidencias en ella.
            if self.fotograma % 24 == 0:
                referencia = self.reconocer(gris, candidata, (self.inicial,))
                if referencia is not None:
                    matriz, observacion = referencia
        elif self.localizado or self.fotograma % 4 == 0:
            referencia = self.reconocer(gris, candidata, (self.inicial, *self.vistas))
            if referencia is not None:
                matriz, observacion = referencia
            puntos = None
        if matriz is None:
            self.interrumpir()
            return np.zeros_like(candidata)

        self.matriz = matriz
        self.observacion = observacion
        piso = cv2.warpPerspective(self.piso, matriz @ self.desde_piso, self.tamano,
                                   flags=cv2.INTER_NEAREST)
        piso = cv2.bitwise_and(piso, candidata)
        self.localizado = True
        self.anterior = gris
        self.puntos = self.esquinas(gris, piso) if puntos is None or len(puntos) < 55 else puntos
        if paso is not None and self.fotograma % 12 == 0:
            self.guardar_vista(gris, piso)
        return piso

    def actualizar(self, imagen):
        piso = self.seguir_imagen(imagen)
        if not self.localizado:
            return imagen, piso, 0
        marcada, cantidad = dibujar(imagen, piso != 0,
                                    contornos_visibles(self.contornos, self.matriz))
        return marcada, piso, cantidad
