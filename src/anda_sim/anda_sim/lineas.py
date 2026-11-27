"""Publica las marcas del corredor observado, con anclaje opcional en odom."""

from collections import deque

from builtin_interfaces.msg import Time as Sello
from geometry_msgs.msg import Point
import numpy as np
from rcl_interfaces.msg import SetParametersResult
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import read_points
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from .ajustes import ANCLAJE, MODOS, declarar
from .anclaje import Anclaje
from .corredor import GROSOR, trazar
from .ejecucion import ejecutar
from .geometria import (
    COLOR_MARCA, MARCAS, ODOM, REINICIO_SEGUIMIENTO, RUMBO, VIGENCIA_MARCAS_NS, rotar, xyz,
)


ESPERA_TF_NS = 150_000_000


class Lineas(Node):
    def __init__(self):
        super().__init__('anda_lineas')
        self.declare_parameter('modo', MODOS[0])
        declarar(self, ANCLAJE)
        self.add_on_set_parameters_callback(self.validar_modo)
        self.modo = self.get_parameter('modo').value
        self.tf = Buffer(node=self)
        self.listener = TransformListener(self.tf, self)
        self.nubes_pendientes = deque(maxlen=6)
        self.corte = None
        self.ids_publicados = set()
        self.invalidar()
        self.create_subscription(
            PointCloud2, '/anda/sensor/nube', self.recibir, qos_profile_sensor_data)
        persistente = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Sello, REINICIO_SEGUIMIENTO, self.reiniciar, persistente)
        self.salida = self.create_publisher(MarkerArray, MARCAS, persistente)
        self.create_timer(0.033, self.procesar)

    def validar_modo(self, parametros):
        valido = all(p.name != 'modo' or p.value in MODOS for p in parametros)
        return SetParametersResult(successful=valido, reason='' if valido else
                                   'El modo debe ser anclado o dinamico.')

    def invalidar(self):
        self.anclaje = Anclaje()
        self.extremos_dinamicos = []
        self.nube_evaluada = None
        self.sello = None

    def reiniciar(self, mensaje):
        self.corte = Time.from_msg(mensaje, clock_type=self.get_clock().clock_type)
        self.nubes_pendientes.clear()
        self.invalidar()
        self.publicar(self.corte)

    def recibir(self, nube):
        sello = Time.from_msg(nube.header.stamp, clock_type=self.get_clock().clock_type)
        if ((self.corte is None or sello >= self.corte)
                and (self.sello is None or sello > self.sello)):
            self.nubes_pendientes.append((sello, nube))

    def procesar(self):
        ahora = self.get_clock().now()
        modo = self.get_parameter('modo').value
        if modo != self.modo:
            self.modo = modo
            self.invalidar()
        if self.sello is not None and not 0 <= (ahora - self.sello).nanoseconds < VIGENCIA_MARCAS_NS:
            self.get_logger().debug('Venció la última captura utilizable del corredor.')
            self.invalidar()

        if self.nubes_pendientes:
            sello, nube = max(self.nubes_pendientes, key=lambda pendiente: pendiente[0].nanoseconds)
            edad = (ahora - sello).nanoseconds
            if 0 <= edad < VIGENCIA_MARCAS_NS:
                try:
                    tf = self.tf.lookup_transform(ODOM, nube.header.frame_id, sello).transform
                except TransformException:
                    if edad >= ESPERA_TF_NS:
                        self.get_logger().debug('Falta el TF al tiempo de captura de la nube.')
                        self.invalidar()
                        self.nubes_pendientes.clear()
                else:
                    self.nubes_pendientes.clear()
                    self.evaluar(nube, sello, tf)
            elif edad >= VIGENCIA_MARCAS_NS:
                self.nubes_pendientes.clear()

        self.publicar(self.get_clock().now())

    def evaluar(self, nube, sello, tf):
        campos = ('x', 'y', 'z', 'label')
        if not set(campos).issubset(campo.name for campo in nube.fields):
            self.invalidar()
            return
        formato = (nube.header.frame_id, nube.width, nube.height, nube.point_step, nube.row_step,
                   nube.is_bigendian, nube.fields)
        captura = (formato, tf, nube.data.tobytes())
        if captura != self.nube_evaluada:
            datos = read_points(nube, field_names=campos)
            puntos = np.column_stack([datos[eje].ravel() for eje in ('x', 'y', 'z')])
            validos = np.isfinite(puntos).all(axis=1)
            if not validos.any():
                self.invalidar()
                return
            origen = xyz(tf.translation)
            mundo = rotar(puntos[validos], tf.rotation) + origen
            frente = rotar(np.array([0.0, 0.0, 1.0]), tf.rotation)
            self.observacion = (mundo, datos['label'].ravel()[validos], origen, frente)
            self.nube_evaluada = captura
            if self.modo == 'dinamico':
                self.extremos_dinamicos = trazar(*self.observacion)

        if self.modo == 'anclado':
            puntos, clases, origen, frente = self.observacion
            try:
                intencion = self.tf.lookup_transform(ODOM, RUMBO, sello).transform
            except TransformException:
                pass  # Con sensores reales basta la pose óptica si no se publica el rumbo.
            else:
                origen = xyz(intencion.translation)
                frente = rotar(np.array([1.0, 0.0, 0.0]), intencion.rotation)
            ajustes = {p.name: p.value for p in self.get_parameters(list(ANCLAJE))}
            self.anclaje.actualizar(puntos, clases, origen, frente, sello.nanoseconds / 1e9, ajustes)
        self.sello = sello

    def publicar(self, ahora):
        restantes = 0
        if self.sello is not None:
            restantes = VIGENCIA_MARCAS_NS - (ahora - self.sello).nanoseconds
        marcadores = []
        activos = set()
        if restantes > 0:
            if self.modo == 'dinamico':
                extremos = self.extremos_dinamicos
                marcas = ((i, par, 1.0) for i, par in enumerate(zip(extremos[::2], extremos[1::2])))
            else:
                marcas = self.anclaje.visibles(ahora.nanoseconds / 1e9)
            for id_marca, puntos, opacidad in marcas:
                activos.add(id_marca)
                marcador = Marker(header=Header(frame_id=ODOM, stamp=self.sello.to_msg()),
                                  ns='anda', id=id_marca, type=Marker.LINE_LIST)
                marcador.pose.orientation.w = 1.0
                marcador.scale.x = GROSOR
                marcador.color.r, marcador.color.g, marcador.color.b = (
                    canal / 255 for canal in COLOR_MARCA)
                marcador.color.a = opacidad
                marcador.lifetime = Duration(nanoseconds=restantes).to_msg()
                # Eleva la visualización de RViz para evitar mezclarla con la malla.
                marcador.points = [Point(x=x, y=y, z=float(z) + 0.012) for x, y, z in puntos]
                marcadores.append(marcador)
        for id_marca in sorted(self.ids_publicados - activos):
            marcadores.append(Marker(header=Header(frame_id=ODOM), ns='anda', id=id_marca,
                                     action=Marker.DELETE))
        if marcadores or self.sello is not None:
            self.salida.publish(MarkerArray(markers=marcadores))
        self.ids_publicados = activos


def main():
    ejecutar(Lineas)
