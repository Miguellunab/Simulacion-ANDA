"""Genera marcas transversales a la mirada sobre el piso observado."""

from collections import deque

from geometry_msgs.msg import Point
import numpy as np
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import read_points
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker

from .ejecucion import ejecutar
from .geometria import ODOM, SUELO, rotar, xyz


CELDA = 0.16
GROSOR = 0.055
MARGEN = GROSOR / 2
FILAS = 32
COLUMNAS = 40
EJE = COLUMNAS // 2
PASO_FILAS = 4
FONDO_MINIMO = 1.28
VIGENCIA_NS = 900_000_000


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
    local = (puntos[:, :2] - origen[:2]) @ np.stack((avance, lateral), axis=1)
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


class Lineas(Node):
    def __init__(self):
        super().__init__('anda_lineas')
        self.tf = Buffer(node=self)
        self.listener = TransformListener(self.tf, self)
        self.nubes_pendientes = deque(maxlen=6)
        self.nube_evaluada = None
        self.create_subscription(
            PointCloud2, '/anda/sensor/nube', self.recibir, qos_profile_sensor_data)
        self.salida = self.create_publisher(Marker, '/anda/lineas', 1)
        self.create_timer(0.04, self.procesar)

    def recibir(self, nube):
        sello = Time.from_msg(nube.header.stamp, clock_type=self.get_clock().clock_type)
        self.nubes_pendientes.append((sello, nube))

    def procesar(self):
        if not self.nubes_pendientes:
            return
        ahora = self.get_clock().now()
        for sello, nube in reversed(self.nubes_pendientes):
            if (ahora - sello).nanoseconds >= VIGENCIA_NS:
                continue
            try:
                tf = self.tf.lookup_transform(ODOM, nube.header.frame_id, sello).transform
            except TransformException:
                # El TF de la nube más reciente puede llegar en el próximo ciclo.
                continue
            while self.nubes_pendientes and self.nubes_pendientes[0][0] <= sello:
                self.nubes_pendientes.popleft()
            self.publicar(nube.header.stamp, self.extremos(nube, tf))
            break

    def extremos(self, nube, tf):
        campos = ('x', 'y', 'z', 'label')
        if not set(campos).issubset(campo.name for campo in nube.fields):
            return []
        formato = (nube.header.frame_id, nube.width, nube.height, nube.point_step, nube.row_step,
                   nube.is_bigendian, nube.fields)
        captura = (formato, tf, nube.data.tobytes())
        if captura == self.nube_evaluada:
            return self.extremos_evaluados
        datos = read_points(nube, field_names=campos)
        puntos = np.column_stack([datos[eje] for eje in ('x', 'y', 'z')])
        validos = np.isfinite(puntos).all(axis=1)
        origen = xyz(tf.translation)
        mundo = rotar(puntos[validos], tf.rotation) + origen
        frente = rotar(np.array([0.0, 0.0, 1.0]), tf.rotation)
        self.extremos_evaluados = trazar(mundo, datos['label'][validos], origen, frente)
        self.nube_evaluada = captura
        return self.extremos_evaluados

    def publicar(self, sello, extremos):
        marcador = Marker(header=Header(frame_id=ODOM, stamp=sello),
                          ns='anda', id=0, type=Marker.LINE_LIST)
        marcador.pose.orientation.w = 1.0
        tiempo = Time.from_msg(sello, clock_type=self.get_clock().clock_type)
        restante = VIGENCIA_NS - (self.get_clock().now() - tiempo).nanoseconds
        if extremos and restante > 0:
            marcador.scale.x = GROSOR
            marcador.color.r, marcador.color.g = 0.0, 0.67
            marcador.color.b, marcador.color.a = 1.0, 1.0
            marcador.lifetime = Duration(nanoseconds=restante).to_msg()
            # Separación visual para evitar que RViz mezcle la línea con la malla del piso.
            marcador.points = [Point(x=x, y=y, z=float(z) + 0.012) for x, y, z in extremos]
        else:
            marcador.action = Marker.DELETE
        self.salida.publish(marcador)


def main():
    ejecutar(Lineas)
