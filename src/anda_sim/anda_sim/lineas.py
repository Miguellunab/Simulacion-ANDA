"""Consume observaciones sincronizadas y publica las marcas del corredor."""

from collections import deque
from itertools import islice
from re import fullmatch
from time import perf_counter

from builtin_interfaces.msg import Time as Sello
from geometry_msgs.msg import Point
import numpy as np
from rcl_interfaces.msg import SetParametersResult
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud, read_points
from std_msgs.msg import Header, String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from .ajustes import ANCLAJE, LINEAS, MODOS, PERCEPCION, declarar, leer
from .anclaje import Anclaje
from .corredor import Estilo, trazar
from .ejecucion import ejecutar
from .geometria import (
    COLOR_MARCA, ELEVACION_RVIZ, MARCAS, METRICAS_LINEAS, NUBE, NUBE_IDEAL, ODOM, PREDICCION,
    PREDICCION_DTYPE, PREDICCION_FIELDS, REINICIO_SEGUIMIENTO, RUMBO, SUELO, rotar, xyz,
)
from .percepcion import segmentar
from .telemetria import publicar_json


ESPERA_TF_NS = 150_000_000


class Lineas(Node):
    def __init__(self):
        super().__init__('anda_lineas')
        self.declare_parameter('modo', MODOS[0])
        self.declare_parameter('color', '#%02x%02x%02x' % COLOR_MARCA)
        self.declare_parameter('filtro_verde', True)
        for ajustes in (ANCLAJE, LINEAS, PERCEPCION):
            declarar(self, ajustes)
        self.add_on_set_parameters_callback(self.validar)
        self.tf = Buffer(node=self)
        self.listener = TransformListener(self.tf, self)
        self.nubes_pendientes = deque(maxlen=16)
        self.corte = self.procesada = None
        self.ids_publicados = set()
        self.anclaje = None
        self.id_base = 0
        self.camara = None
        self.estado = 'esperando'
        self.ultimo_estado = None
        self.caducadas = self.sin_tf = 0
        self.config = None
        self.sincronizar()
        self.create_subscription(PointCloud2, NUBE, self.recibir, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, NUBE_IDEAL,
                                 lambda nube: self.recibir(nube, True), qos_profile_sensor_data)
        persistente = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Sello, REINICIO_SEGUIMIENTO, self.reiniciar, persistente)
        self.salida = self.create_publisher(MarkerArray, MARCAS, persistente)
        self.prediccion = self.create_publisher(PointCloud2, PREDICCION, qos_profile_sensor_data)
        self.metricas = self.create_publisher(String, METRICAS_LINEAS, 10)
        self.create_timer(0.02, self.procesar)

    def validar(self, parametros):
        valido = all((p.name != 'modo' or p.value in MODOS)
                     and (p.name != 'color' or fullmatch(r'#[0-9a-fA-F]{6}', p.value))
                     for p in parametros)
        return SetParametersResult(successful=valido,
                                   reason='' if valido else 'Modo o color inválido (#RRGGBB).')

    def sincronizar(self):
        linea = leer(self, LINEAS)
        estilo = Estilo(linea['grosor_cm'] / 100, linea['longitud_m'], linea['separacion_m'],
                        int(linea['cantidad']))
        modo, color, filtro = (p.value for p in self.get_parameters(['modo', 'color', 'filtro_verde']))
        self.modo, self.estilo, self.filtro = modo, estilo, filtro
        self.color = tuple(int(color[i:i + 2], 16) / 255 for i in (1, 3, 5))
        self.vigencia_ns = int(linea['caducidad_ms'] * 1e6)
        self.percepcion = leer(self, PERCEPCION)
        config = (modo, estilo, filtro, self.percepcion)
        if config != self.config:
            self.config = config
            self.invalidar('esperando')

    def invalidar(self, estado):
        if self.anclaje is not None:
            self.id_base = max(self.id_base + self.estilo.cantidad + 1, self.anclaje.siguiente_id)
        self.anclaje = Anclaje(self.estilo)
        self.anclaje.siguiente_id = self.id_base
        self.extremos_dinamicos = []
        self.sello = None
        self.estado = estado

    def reiniciar(self, mensaje):
        corte = Time.from_msg(mensaje, clock_type=self.get_clock().clock_type)
        self.corte = corte
        self.nubes_pendientes = deque(
            (pendiente for pendiente in self.nubes_pendientes if pendiente[0] >= corte), maxlen=16)
        if self.procesada is None or self.procesada < corte:
            self.invalidar('reinicio')
            self.publicar(corte)

    def recibir(self, nube, ideal=False):
        sello = Time.from_msg(nube.header.stamp, clock_type=self.get_clock().clock_type)
        if ((self.corte is None or sello >= self.corte)
                and (self.procesada is None or sello > self.procesada)):
            self.nubes_pendientes.append((sello, nube, ideal, self.get_clock().now()))

    def tomar_captura(self, ahora):
        pendientes = deque(maxlen=self.nubes_pendientes.maxlen)
        ordenadas = sorted(self.nubes_pendientes, key=lambda p: p[0].nanoseconds, reverse=True)
        self.nubes_pendientes = pendientes
        descarte = None
        for pendiente in ordenadas:
            sello, nube, ideal, recibida = pendiente
            edad = (ahora - sello).nanoseconds
            if edad < 0:
                pendientes.append(pendiente)
                continue
            if edad >= self.vigencia_ns:
                self.caducadas += 1
                descarte = 'captura_caducada'
                continue
            try:
                tf = self.tf.lookup_transform(ODOM, nube.header.frame_id, sello).transform
            except TransformException:
                if (ahora - recibida).nanoseconds < ESPERA_TF_NS:
                    pendientes.append(pendiente)
                else:
                    self.sin_tf += 1
                    descarte = 'sin_tf'
            else:
                self.procesada = sello
                return sello, nube, ideal, tf, recibida
        if descarte is not None and self.sello is None:
            self.estado = descarte
        return None

    def procesar(self):
        ahora = self.get_clock().now()
        self.sincronizar()
        if self.sello is not None and (ahora - self.sello).nanoseconds >= self.vigencia_ns:
            self.invalidar('sin_captura_vigente')

        captura = self.tomar_captura(ahora)
        detalle = {}
        if captura is not None:
            sello, nube, ideal, tf, recibida = captura
            inicio = perf_counter()
            camara = 'ideal' if ideal else 'percepcion'
            if self.camara != camara:
                self.invalidar('esperando')
                self.camara = camara
            detalle = self.evaluar(nube, sello, tf, ideal)
            detalle.update(captura_ns=sello.nanoseconds,
                           recepcion_ms=(recibida - sello).nanoseconds / 1e6,
                           procesamiento_ms=(perf_counter() - inicio) * 1000)

        ahora = self.get_clock().now()
        if captura is not None:
            detalle['latencia_ms'] = (ahora - sello).nanoseconds / 1e6
        cantidad = self.publicar(ahora)
        estado = (self.estado, cantidad, self.caducadas, self.sin_tf)
        if detalle or estado != self.ultimo_estado:
            publicar_json(self.metricas, sello_ns=ahora.nanoseconds, estado=self.estado,
                          modo=self.modo, camara=self.camara, marcas=cantidad,
                          descartes_caducidad=self.caducadas, descartes_tf=self.sin_tf, **detalle)
        self.ultimo_estado = estado

    def evaluar(self, nube, sello, tf, ideal):
        disponibles = {campo.name for campo in nube.fields}
        requeridos = {'x', 'y', 'z'}
        if ideal:
            requeridos.add('label')
        elif self.filtro:
            requeridos.add('rgb')
        if not requeridos <= disponibles:
            self.invalidar('campos_incompletos')
            return {}
        campos = requeridos | ({'rgb', 'pixel'} & disponibles)
        datos = read_points(nube, field_names=list(campos)).ravel()
        puntos = np.column_stack([datos[eje] for eje in ('x', 'y', 'z')])
        validos = np.isfinite(puntos).all(axis=1) & (puntos[:, 2] > 0)
        origen = xyz(tf.translation)
        mundo = rotar(puntos[validos], tf.rotation) + origen
        frente = rotar(np.array([0.0, 0.0, 1.0]), tf.rotation)
        plano = None
        if ideal:
            clases = datos['label'][validos]
        else:
            rgb = None
            if 'rgb' in campos and self.filtro:
                empaquetado = datos['rgb'][validos].view(np.uint32)
                rgb = np.column_stack([(empaquetado >> bits) & 255 for bits in (16, 8, 0)])
            clases, plano = segmentar(mundo, rgb, origen, self.percepcion['tolerancia_cm'] / 100,
                                      self.percepcion['pendiente_deg'], self.filtro)
        if 'pixel' in campos:
            salida = np.empty(len(clases), dtype=PREDICCION_DTYPE)
            salida['pixel'], salida['label'] = datos['pixel'][validos], clases
            self.prediccion.publish(create_cloud(nube.header, PREDICCION_FIELDS, salida))

        detalle = dict(puntos=len(clases), puntos_suelo=int(np.count_nonzero(clases == SUELO)))
        if not detalle['puntos_suelo']:
            self.invalidar('sin_puntos' if not len(clases) else 'sin_suelo')
            return detalle
        if self.modo == 'anclado':
            try:
                intencion = self.tf.lookup_transform(ODOM, RUMBO, sello).transform
            except TransformException:
                pass  # Un adaptador real solo necesita publicar la pose óptica.
            else:
                origen = xyz(intencion.translation)
                frente = rotar(np.array([1.0, 0.0, 0.0]), intencion.rotation)
            self.anclaje.actualizar(mundo, clases, origen, frente, sello.nanoseconds / 1e9,
                                   leer(self, ANCLAJE), plano)
        else:
            self.extremos_dinamicos = trazar(mundo, clases, origen, frente, self.estilo, plano)
        self.estado = 'evaluada'
        self.sello = sello
        return detalle

    def publicar(self, ahora):
        restantes = self.vigencia_ns - (ahora - self.sello).nanoseconds if self.sello else 0
        marcadores = []
        activos = set()
        if restantes > 0:
            if self.modo == 'dinamico':
                extremos = self.extremos_dinamicos
                marcas = ((i, par, 1.0) for i, par in enumerate(
                    zip(extremos[::2], extremos[1::2]), self.id_base))
            else:
                marcas = self.anclaje.visibles(ahora.nanoseconds / 1e9)
            for id_marca, puntos, opacidad in islice(marcas, self.estilo.cantidad):
                activos.add(id_marca)
                marcador = Marker(header=Header(frame_id=ODOM, stamp=self.sello.to_msg()),
                                  ns='anda', id=id_marca, type=Marker.LINE_LIST)
                marcador.pose.orientation.w = 1.0
                marcador.scale.x = self.estilo.grosor
                marcador.color.r, marcador.color.g, marcador.color.b = self.color
                marcador.color.a = opacidad
                marcador.lifetime = Duration(nanoseconds=restantes).to_msg()
                marcador.points = [Point(x=x, y=y, z=float(z) + ELEVACION_RVIZ) for x, y, z in puntos]
                marcadores.append(marcador)
        for id_marca in sorted(self.ids_publicados - activos):
            marcadores.append(Marker(header=Header(frame_id=ODOM), ns='anda', id=id_marca,
                                     action=Marker.DELETE))
        if marcadores:
            self.salida.publish(MarkerArray(markers=marcadores))
        self.ids_publicados = activos
        return len(activos)


def main():
    ejecutar(Lineas)
