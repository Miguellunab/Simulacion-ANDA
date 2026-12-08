# SPDX-License-Identifier: Apache-2.0
"""Envía las marcas simuladas de ANDA al renderizador VITURE por UDP."""

import math
import socket
import struct

from builtin_interfaces.msg import Time as Sello
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from .geometria import MARCAS, ODOM, REINICIO_SEGUIMIENTO


MAGIA = b'ANDA'
VERSION = 1
ENCABEZADO = struct.Struct('!4sBBIHH7f')
REGISTRO = struct.Struct('!iB11fH')
LINK = 'glasses_link'
PUERTO_DEFECTO = 45454


class VitureUdp(Node):
    def __init__(self):
        super().__init__('anda_viture_udp')
        self.declare_parameter('host', '255.255.255.255')
        self.declare_parameter('port', PUERTO_DEFECTO)
        host = self.get_parameter('host').value
        port = self.get_parameter('port').value
        if not 1 <= port <= 65535:
            raise ValueError('El puerto VITURE debe estar entre 1 y 65535.')

        self.destino = (host, port)
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        if host == '255.255.255.255' or host.endswith('.255'):
            self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)

        self.tf = Buffer(node=self)
        self.listener = TransformListener(self.tf, self)
        self.ancla = None
        self.revision_ancla = 0
        self.secuencia = 0
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(MarkerArray, MARCAS, self.recibir_marcas, qos)
        self.create_subscription(Sello, REINICIO_SEGUIMIENTO, self.reiniciar_ancla, qos)
        self.get_logger().info(f'Enviando {MARCAS} a {host}:{port}.')

    def reiniciar_ancla(self, _mensaje):
        self.ancla = None
        self.revision_ancla = (self.revision_ancla + 1) & 0xffff

    def capturar_ancla(self):
        if self.ancla is not None:
            return self.ancla
        try:
            transform = self.tf.lookup_transform(ODOM, LINK, Time()).transform
        except TransformException:
            return None
        p, q = transform.translation, transform.rotation
        self.ancla = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
        self.get_logger().info('Ancla inicial de la escena simulada recibida por TF.')
        return self.ancla

    @staticmethod
    def registros(mensaje):
        registros = []
        for marca in mensaje.markers:
            if marca.action == Marker.DELETEALL:
                registros.append(REGISTRO.pack(-1, Marker.DELETEALL, *([0.0] * 11), 0))
                continue
            if marca.action == Marker.DELETE:
                registros.append(REGISTRO.pack(marca.id, Marker.DELETE, *([0.0] * 11), 0))
                continue
            if marca.action != Marker.ADD or marca.type != Marker.LINE_LIST or len(marca.points) != 2:
                continue

            p1, p2 = marca.points
            valores = (p1.x, p1.y, p1.z, p2.x, p2.y, p2.z, marca.scale.x,
                       marca.color.r, marca.color.g, marca.color.b, marca.color.a)
            if not all(math.isfinite(valor) for valor in valores):
                continue
            duracion = marca.lifetime.sec + marca.lifetime.nanosec / 1e9
            ttl_ms = 65535 if duracion <= 0.0 else min(65535, max(1, round(duracion * 1000)))
            registros.append(REGISTRO.pack(marca.id, Marker.ADD, *valores, ttl_ms))
        return registros

    def recibir_marcas(self, mensaje):
        ancla = self.capturar_ancla()
        if ancla is None:
            return
        registros = self.registros(mensaje)
        if len(registros) > 1200:
            self.get_logger().warning('Se descartó un paquete VITURE demasiado grande.')
            return
        cabecera = ENCABEZADO.pack(MAGIA, VERSION, 1, self.secuencia,
                                   len(registros), self.revision_ancla, *ancla)
        try:
            self.socket.sendto(cabecera + b''.join(registros), self.destino)
        except OSError as error:
            self.get_logger().warning(f'No se pudo enviar el paquete VITURE: {error}')
            return
        self.secuencia = (self.secuencia + 1) & 0xffffffff

    def destroy_node(self):
        self.socket.close()
        super().destroy_node()


def main(args=None):
    import rclpy

    rclpy.init(args=args)
    node = VitureUdp()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
