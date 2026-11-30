"""Estima la pose de la cámara con puntos métricos levantados del piso."""

from dataclasses import dataclass
from math import cos, radians, sin

import cv2
import numpy as np


@dataclass(frozen=True)
class PoseOptica:
    posicion: np.ndarray
    rotacion: np.ndarray  # Ejes ópticos expresados en el marco de odometría.

    def cuaternion(self):
        eje_angulo = cv2.Rodrigues(self.rotacion)[0].ravel()
        angulo = np.linalg.norm(eje_angulo)
        vector = eje_angulo * (sin(angulo / 2) / angulo) if angulo > 1e-9 else eje_angulo / 2
        return *vector, cos(angulo / 2)

    def velocidad_desde(self, anterior, segundos):
        lineal = self.rotacion.T @ (self.posicion - anterior.posicion) / segundos
        angular = cv2.Rodrigues(anterior.rotacion.T @ self.rotacion)[0].ravel() / segundos
        return lineal, angular


class OdometriaVisual:
    def __init__(self, imagen, altura, inclinacion):
        self.intrinsecos = np.array([[imagen.fx, 0., imagen.cx],
                                    [0., imagen.fy, imagen.cy], [0., 0., 1.]])
        angulo = radians(inclinacion)
        # Marco ROS de suelo: x adelante, y izquierda y z arriba. La cámara
        # inicial está sobre (0, 0) y su marco óptico usa z hacia delante.
        plano = np.array([[0., -1., 0.],
                          [-sin(angulo), 0., altura * cos(angulo)],
                          [cos(angulo), 0., altura * sin(angulo)]])
        self.piso_desde_imagen = np.linalg.inv(self.intrinsecos @ plano)

    def estimar(self, observacion):
        matriz = observacion.desde_inicio
        origen = np.column_stack((observacion.origen, np.ones(len(observacion.origen))))
        try:
            rayos = (self.piso_desde_imagen @ np.linalg.inv(matriz)) @ origen.T
        except np.linalg.LinAlgError:
            return None
        validos = (rayos[2] > 1e-6) & np.isfinite(rayos).all(axis=0)
        xy = (rayos[:2, validos] / rayos[2, validos]).T
        if len(xy) < 6:
            return None
        objeto = np.column_stack((xy, np.zeros(len(xy))))
        destino = np.ascontiguousarray(observacion.destino[validos], dtype=np.float64)
        try:
            exito, giro, traslacion = cv2.solvePnP(
                objeto, destino, self.intrinsecos, None, flags=cv2.SOLVEPNP_ITERATIVE)
        except cv2.error:
            return None
        if not exito or not np.isfinite(giro).all() or not np.isfinite(traslacion).all():
            return None
        rotacion = cv2.Rodrigues(giro)[0].T
        posicion = -rotacion @ traslacion.ravel()
        if posicion[2] <= 0 or np.any((objeto - posicion) @ rotacion[:, 2] <= 0):
            return None
        pixeles, _ = cv2.projectPoints(objeto, giro, traslacion, self.intrinsecos, None)
        if np.median(np.linalg.norm(pixeles.reshape(-1, 2) - destino, axis=1)) > 2.5:
            return None
        return PoseOptica(posicion, rotacion)
