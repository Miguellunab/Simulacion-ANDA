"""Genera marcas transversales en las celdas de piso observadas."""

from collections import deque
from dataclasses import dataclass

from geometry_msgs.msg import Point
import numpy as np
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import read_points
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker

from .ejecucion import ejecutar
from .geometria import GUIAS_ADAPTABLES, ODOM, SUELO, rotar, xyz


CELDA = 0.16
GROSOR = 0.055
MARGEN = GROSOR / 2
VIGENCIA_NS = 900_000_000


@dataclass
class Marca:
    inicio: np.ndarray
    direccion: np.ndarray
    largo: float
    tramos: list

    def limites_desde(self, observador):
        if observador is None:
            return 0.0, self.largo
        diferencia = observador - self.inicio
        lateral = diferencia @ self.direccion
        profundidad = np.linalg.norm(diferencia - lateral * self.direccion)
        # Ensancha en perspectiva, con tope para conservar una franja legible.
        mitad = min(self.largo / 2, 1.60, 0.74 + 0.40 * profundidad)
        centro = np.clip(lateral, mitad, self.largo - mitad)
        return centro - mitad, centro + mitad


def dividir(guias):
    """Precalcula las celdas que toca cada tramo corto, incluido el grosor."""
    marcas = []
    for a, b in guias:
        longitud = np.linalg.norm(b - a)
        if longitud < 1e-6:
            continue
        direccion = (b - a) / longitud
        distancias = np.linspace(0, longitud, int(np.ceil(longitud / (CELDA / 4))) + 1)
        vertices = a + distancias[:, None] * direccion
        segmentos = []
        for i, (inicio, fin) in enumerate(zip(vertices[:-1], vertices[1:])):
            bajo = np.floor((np.minimum(inicio, fin) - MARGEN) / CELDA).astype(int)
            alto = np.floor((np.maximum(inicio, fin) + MARGEN) / CELDA).astype(int)
            celdas = {(x, y) for x in range(bajo[0], alto[0] + 1)
                      for y in range(bajo[1], alto[1] + 1)}
            segmentos.append((distancias[i], distancias[i + 1], celdas))
        marcas.append(Marca(a, direccion, longitud, segmentos))
    return marcas


def trazar(puntos, clases, marcas, observador=None):
    """Recorta las guías ancladas a las celdas de piso observadas."""
    es_suelo = clases == SUELO
    suelo = puntos[es_suelo]
    if len(suelo) < 12:
        return []

    # Primer ejercicio: una superficie nivelada en un marco alineado a gravedad.
    nivel = np.median(suelo[:, 2])
    suelo = suelo[np.abs(suelo[:, 2] - nivel) <= 0.035]
    celdas = np.floor(suelo[:, :2] / CELDA).astype(int)
    unicas, conteos = np.unique(celdas, axis=0, return_counts=True)
    observadas = {tuple(celda) for celda in unicas[conteos >= 3]}
    bloqueadas = {tuple(celda) for celda in
                  np.floor(puntos[~es_suelo, :2] / CELDA).astype(int)}
    permitidas = observadas - bloqueadas

    extremos = []
    for marca in marcas:
        desde, hasta = marca.limites_desde(observador)
        continuo = []
        for a, b, celdas in marca.tramos:
            inicio, fin = max(a, desde), min(b, hasta)
            if fin - inicio <= 1e-6:
                continue
            if celdas <= permitidas:
                if not continuo:
                    continuo.append((*(marca.inicio + inicio * marca.direccion), nivel))
                continuo[1:] = [(*(marca.inicio + fin * marca.direccion), nivel)]
            elif continuo:
                extremos.extend(continuo)
                continuo.clear()
        extremos.extend(continuo)
    return extremos


class Lineas(Node):
    def __init__(self):
        super().__init__('anda_lineas')
        self.tf = Buffer(node=self)
        self.listener = TransformListener(self.tf, self)
        self.nubes_pendientes = deque(maxlen=6)
        self.nube_evaluada = None
        self.marcas = []
        self.ancho_adaptable = False
        self.sello_guias = None
        estatico = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Marker, '/anda/guias_candidatas', self.recibir_guias, estatico)
        self.create_subscription(
            PointCloud2, '/anda/sensor/nube', self.recibir, qos_profile_sensor_data)
        self.salida = self.create_publisher(Marker, '/anda/lineas', 1)
        self.create_timer(0.04, self.procesar)

    def recibir_guias(self, guias):
        if (guias.header.frame_id != ODOM or guias.type != Marker.LINE_LIST
                or len(guias.points) % 2):
            return
        coordenadas = np.array([(p.x, p.y) for p in guias.points]).reshape(-1, 2, 2)
        self.marcas = dividir(coordenadas[np.isfinite(coordenadas).all(axis=(1, 2))])
        self.ancho_adaptable = guias.ns == GUIAS_ADAPTABLES
        self.sello_guias = Time.from_msg(guias.header.stamp,
                                        clock_type=self.get_clock().clock_type)
        self.nube_evaluada = None
        self.publicar(guias.header.stamp, [])

    def recibir(self, nube):
        sello = Time.from_msg(nube.header.stamp, clock_type=self.get_clock().clock_type)
        self.nubes_pendientes.append((sello, nube))

    def procesar(self):
        if self.sello_guias is None or not self.nubes_pendientes:
            return
        ahora = self.get_clock().now()
        for sello, nube in reversed(self.nubes_pendientes):
            if sello < self.sello_guias or (ahora - sello).nanoseconds >= VIGENCIA_NS:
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
        observador = origen[:2] if self.ancho_adaptable else None
        self.extremos_evaluados = trazar(mundo, datos['label'][validos], self.marcas, observador)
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
