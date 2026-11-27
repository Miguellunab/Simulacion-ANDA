"""Cruza las predicciones con una referencia que el nodo de líneas no consume."""

from collections import OrderedDict
from math import acos, degrees

import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, PointCloud2
from sensor_msgs_py.point_cloud2 import read_points
from std_msgs.msg import String

from .ejecucion import ejecutar
from .geometria import ETIQUETAS, METRICAS_SUELO, PREDICCION, SUELO, rotar, xyz
from .mundos import ALTURA_SUELO, altura_terreno, pavimento
from .telemetria import publicar_json, sello_ns


def dividir(a, b):
    return float(a / b) if b else None


def puntuar(referencia, pixeles, etiquetas):
    dentro = pixeles < len(referencia)
    pixeles, etiquetas = pixeles[dentro], etiquetas[dentro]
    reales = referencia[pixeles]
    observados = reales != 0
    reales, etiquetas = reales[observados], etiquetas[observados]
    suelo = reales == SUELO
    predicho = etiquetas == SUELO
    vp = int(np.count_nonzero(suelo & predicho))
    fp = int(np.count_nonzero(~suelo & predicho))
    fn = int(np.count_nonzero(suelo & ~predicho))
    total_suelo = int(np.count_nonzero(referencia == SUELO))
    return dict(vp=vp, fp=fp, fn=fn, observados=len(reales), referencia=int(np.count_nonzero(
        referencia)), suelo_referencia=total_suelo, precision=dividir(vp, vp + fp),
        recall_observado=dividir(vp, vp + fn), iou_observada=dividir(vp, vp + fp + fn),
        recall_total=dividir(vp, total_suelo),
        fp_por_clase={str(clase): int(np.count_nonzero((reales == clase) & predicho))
                      for clase in np.unique(reales[~suelo])})


class Evaluacion(Node):
    def __init__(self):
        super().__init__('anda_evaluacion')
        self.referencias = OrderedDict()
        self.predicciones = OrderedDict()
        self.salida = self.create_publisher(String, METRICAS_SUELO, 10)
        self.create_subscription(Image, ETIQUETAS, self.referencia, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, PREDICCION, self.prediccion, qos_profile_sensor_data)

    def referencia(self, mensaje):
        self.recibir(mensaje, self.referencias)

    def prediccion(self, mensaje):
        self.recibir(mensaje, self.predicciones)

    def recibir(self, mensaje, cola):
        sello = sello_ns(mensaje.header.stamp)
        cola[sello] = mensaje
        if sello in self.referencias and sello in self.predicciones:
            referencia = self.referencias.pop(sello)
            prediccion = self.predicciones.pop(sello)
            etiquetas = np.frombuffer(referencia.data, dtype=np.uint8)
            datos = read_points(prediccion, field_names=('pixel', 'label'))
            publicar_json(self.salida, captura_ns=sello,
                          **puntuar(etiquetas, datos['pixel'], datos['label']))
        if len(cola) > 40:
            cola.popitem(last=False)


def error_pose(real, estimada):
    diferencia = xyz(real.translation) - xyz(estimada.translation)
    a, b = real.rotation, estimada.rotation
    producto = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w
    return float(100 * np.linalg.norm(diferencia)), 2 * degrees(acos(min(1.0, abs(producto))))


def extremos_fisicos(puntos, real, estimada):
    rotacion = rotar(np.eye(3), estimada.rotation)
    local = (puntos - xyz(estimada.translation)) @ rotacion.T
    return rotar(local, real.rotation) + xyz(real.translation)


def muestras_huella(extremos, ancho):
    a, b = extremos
    delta = b - a
    largo = np.linalg.norm(delta)
    lateral = np.cross(delta, [0, 0, 1])
    norma = np.linalg.norm(lateral)
    if norma < 1e-8:
        return extremos
    centro = a + np.linspace(0, 1, max(2, int(np.ceil(largo / 0.025)) + 1))[:, None] * delta
    franjas = np.linspace(-ancho / 2, ancho / 2, max(3, int(np.ceil(ancho / 0.025)) + 1))
    return (centro[:, None, :] + franjas[:, None] * lateral / norma).reshape(-1, 3)


def transitable(xy, cajas, escenario):
    piso = cajas[0]
    valido = ((xy >= piso.minimo[:2]) & (xy <= piso.maximo[:2])).all(axis=1)
    if escenario == 'exterior':
        valido &= pavimento().contiene(xy)
    for caja in cajas[1:]:
        if caja.clase != SUELO and caja.minimo[2] < ALTURA_SUELO + 1.8 and caja.maximo[2] > ALTURA_SUELO:
            valido &= ~((xy >= caja.minimo[:2]) & (xy <= caja.maximo[:2])).all(axis=1)
    return valido


def rms_cm(errores):
    return float(100 * np.sqrt(np.mean(errores))) if errores else None


class AuditorMarcas:
    def __init__(self):
        self.primeras = {}
        self.anteriores = {}

    def auditar(self, marcas, real, estimada, cajas, escenario):
        actuales = {}
        error_registro, error_altura, salto, desplazamiento = [], [], [], []
        no_transitables = n = en_desnivel = 0
        for identificador, (puntos, _, ancho, _) in marcas.items():
            fisicos = extremos_fisicos(puntos, real, estimada)
            actuales[identificador] = fisicos
            huella = muestras_huella(fisicos, ancho)
            n += len(huella)
            no_transitables += int(np.count_nonzero(~transitable(huella[:, :2], cajas, escenario)))
            altura = altura_terreno(huella[:, :2], cajas)
            en_desnivel += int(np.count_nonzero(altura > ALTURA_SUELO + 0.05))
            error_altura.extend((huella[:, 2] - altura) ** 2)
            error_registro.extend(((fisicos - puntos) ** 2).sum(axis=1))
            if identificador in self.anteriores:
                salto.extend(((fisicos - self.anteriores[identificador]) ** 2).sum(axis=1))
                desplazamiento.extend(((fisicos - self.primeras[identificador]) ** 2).sum(axis=1))
        self.primeras = {clave: self.primeras.get(clave, extremos)
                         for clave, extremos in actuales.items()}
        self.anteriores = actuales
        return dict(marcas=len(actuales), muestras=n, muestras_no_transitables=no_transitables,
                    muestras_en_desnivel=en_desnivel,
                    fraccion_no_transitable=dividir(no_transitables, n),
                    error_registro_cm=rms_cm(error_registro), error_altura_cm=rms_cm(error_altura),
                    salto_cm=rms_cm(salto), desplazamiento_cm=rms_cm(desplazamiento))


def main():
    ejecutar(Evaluacion)
