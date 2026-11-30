"""Publica fotogramas RGB24 recibidos por stdin desde un capturador local."""

import os
import select
import sys

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Header

from .camara_mensajes import ENTRADA_RGB, IMAGEN_RECIENTE


def publicar(nodo, entrada):
    ancho = nodo.declare_parameter('ancho', 320).value
    alto = nodo.declare_parameter('alto', 240).value
    if min(ancho, alto) < 64:
        raise ValueError('La captura requiere un ancho y alto de al menos 64 píxeles.')
    salida = nodo.create_publisher(Image, ENTRADA_RGB, IMAGEN_RECIENTE)
    fotograma = bytearray()
    longitud = ancho * alto * 3
    while rclpy.ok():
        if not select.select([entrada], [], [], 0.25)[0]:
            continue
        datos = os.read(entrada, longitud - len(fotograma))
        if not datos:
            if fotograma:
                nodo.get_logger().error('El flujo terminó con un fotograma incompleto.')
                return 1
            return 0
        fotograma.extend(datos)
        if len(fotograma) == longitud:
            sello = nodo.get_clock().now().to_msg()
            salida.publish(Image(
                header=Header(stamp=sello, frame_id='anda_camara_optica'),
                width=ancho, height=alto, encoding='rgb8', step=ancho * 3,
                data=fotograma,
            ))
            fotograma.clear()
    return 0


def main():
    rclpy.init()
    nodo = Node('anda_captura_rgb')
    try:
        return publicar(nodo, sys.stdin.fileno())
    except KeyboardInterrupt:
        return 0
    finally:
        nodo.destroy_node()
        rclpy.try_shutdown()
