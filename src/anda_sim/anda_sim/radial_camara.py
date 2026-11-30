"""Adapta la geometría radial al plano seguido por la cámara USB."""

from math import atan2, cos, expm1, hypot, isfinite, remainder, sin, tau, trunc

import numpy as np

from .anclaje_visual import contornos_visibles
from .mapa_marcas import muestrear_corredor
from .piso_rgb import dibujar
from .radial import MallaRadial, mirada_horizontal


class RadialCamara:
    def __init__(self, piso_desde_imagen, configuracion, *, grosor, frecuencia,
                 suavizado_giro, suavizado_posicion, umbral_recentrado):
        valores = (grosor, frecuencia, suavizado_giro, suavizado_posicion, umbral_recentrado)
        if not all(map(isfinite, valores)) or not (
                0 < grosor < configuracion.separacion_lineas and 1 <= frecuencia <= 60
                and suavizado_giro >= 0 and suavizado_posicion >= 0
                and (umbral_recentrado == 0
                     or 2 * configuracion.separacion_lineas <= umbral_recentrado
                     < configuracion.radio_maximo)):
            raise ValueError('Revisa el grosor, la frecuencia, el suavizado y el recentrado radial.')
        self.imagen_desde_piso = np.linalg.inv(piso_desde_imagen)
        self.configuracion = configuracion
        self.grosor = grosor
        self.intervalo = 1 / frecuencia
        self.suavizado_giro = suavizado_giro
        self.suavizado_posicion = suavizado_posicion
        self.umbral_recentrado = umbral_recentrado
        self.malla = None
        self.ultimo = None
        self.recentrando = False
        self.contornos = ()

    @staticmethod
    def peso(dt, constante):
        return -expm1(-dt / constante) if constante else 1.0

    def recentrar(self, mirada, dt):
        if not self.umbral_recentrado:
            return
        centro = np.array(self.malla.centro[:2])
        delta = self.posicion - centro
        distancia = hypot(*delta)
        if self.recentrando:
            self.recentrando = distancia > self.umbral_recentrado / 2
        else:
            self.recentrando = distancia > self.umbral_recentrado
        if not self.recentrando:
            return

        # En avance recto, un múltiplo de la separación conserva la fase de las guías.
        lateral = np.array([-mirada[1], mirada[0]])
        paso = self.configuracion.separacion_lineas
        longitudinal = trunc((delta @ mirada) / paso) * paso
        limite_lateral = 0.35 * dt
        desplazamiento = float(np.clip(delta @ lateral, -limite_lateral, limite_lateral))
        if longitudinal or desplazamiento:
            centro += longitudinal * np.asarray(mirada) + desplazamiento * lateral
            self.malla = MallaRadial((*centro, 0.), self.configuracion)

    def actualizar(self, pose, mirada, instante):
        giro = atan2(mirada[1], mirada[0])
        dt = 0.0 if self.ultimo is None else min(0.5, instante - self.ultimo)
        if self.ultimo is None:
            self.posicion = pose.posicion[:2].copy()
            self.giro = giro
        else:
            self.posicion += self.peso(dt, self.suavizado_posicion) * (
                pose.posicion[:2] - self.posicion)
            self.giro += self.peso(dt, self.suavizado_giro) * remainder(giro - self.giro, tau)
        self.ultimo = instante
        mirada = cos(self.giro), sin(self.giro)
        if self.malla is None:
            self.malla = MallaRadial(pose.posicion, self.configuracion)
        self.recentrar(mirada, dt)
        mitad = np.array(mirada) * (self.grosor / 2)
        contornos = []
        for linea in self.malla.lineas((*self.posicion, 0.), mirada):
            inicio, fin = np.array([linea.inicio[:2], linea.fin[:2]])
            contornos.append(np.array([inicio - mitad, fin - mitad, fin + mitad, inicio + mitad]))
        self.contornos = tuple(contornos)

    def ampliar(self, candidata, matriz, pose):
        rumbo = mirada_horizontal(pose.rotacion[:, 2], self.configuracion.minimo_horizontal)
        if rumbo is None:
            return np.zeros_like(candidata)
        _, _, observado = muestrear_corredor(
            candidata, matriz @ self.imagen_desde_piso, pose.posicion[:2], rumbo)
        return observado

    def dibujar(self, imagen, mascara, matriz, pose, instante):
        mirada = (None if pose is None else
                  mirada_horizontal(pose.rotacion[:, 2], self.configuracion.minimo_horizontal))
        if mirada is None:
            self.ultimo = None
            return imagen, 0
        if self.ultimo is None or instante - self.ultimo >= self.intervalo:
            self.actualizar(pose, mirada, instante)
        contornos = contornos_visibles(self.contornos, matriz @ self.imagen_desde_piso)
        return dibujar(imagen, mascara != 0, contornos, segmento_unico=True)
