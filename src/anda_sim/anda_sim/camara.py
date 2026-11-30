"""Analiza una imagen ROS y publica las marcas proyectadas sobre el RGB."""

from time import monotonic

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Quaternion, TransformStamped, Vector3
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

from .anclaje_visual import AnclajeVisual
from .camara_mensajes import ENTRADA_RGB, IMAGEN_RECIENTE
from .mapa_marcas import MapaMarcas
from .odometria_visual import OdometriaVisual
from .piso_rgb import PisoRGB, referencia_piso
from .radial import ConfiguracionRadial
from .radial_camara import RadialCamara


INTERVALO_REFERENCIA = 0.5
MARCO_ODOM = 'anda_odom_visual'
MARCO_OPTICO = 'anda_camara_visual_optica'


class Camara(Node):
    def __init__(self):
        super().__init__('anda_camara')
        fijo = ParameterDescriptor(read_only=True)
        self.visor = self.declare_parameter('visor', True, fijo).value
        self.clahe = self.declare_parameter('clahe', False, fijo).value
        self.altura = self.declare_parameter('altura_m', 1.2, fijo).value
        self.inclinacion = self.declare_parameter('inclinacion_deg', 30.0, fijo).value
        self.fov = self.declare_parameter('fov_horizontal_deg', 65.0, fijo).value
        self.geometria = self.declare_parameter('geometria', 'radial', fijo).value
        if self.geometria not in ('radial', 'corredor'):
            raise ValueError('geometria debe ser radial o corredor.')
        self.referencia_automatica = self.declare_parameter(
            'referencia_automatica', self.geometria == 'corredor', fijo).value
        if self.geometria == 'radial':
            separacion = self.declare_parameter('separacion_m', 0.64, fijo).value
            self.configuracion_radial = ConfiguracionRadial(
                separacion_radial=separacion, separacion_lineas=separacion,
                longitud=self.declare_parameter('longitud_m', 1.10, fijo).value,
                radio_maximo=self.declare_parameter('radio_maximo_m', 4.0, fijo).value,
                max_lineas=self.declare_parameter('max_lineas', 6, fijo).value,
                minimo_horizontal=0.15)
            self.ajustes_radiales = {
                'grosor': self.declare_parameter('grosor_m', 0.067, fijo).value,
                'frecuencia': self.declare_parameter('frecuencia_geometria_hz', 15.0, fijo).value,
                'suavizado_giro': self.declare_parameter('suavizado_giro_s', 0.18, fijo).value,
                'suavizado_posicion': self.declare_parameter('suavizado_posicion_s', 0.2, fijo).value,
                'umbral_recentrado': self.declare_parameter('recentrado_m', 2.0, fijo).value,
            }
        if not (0.2 <= self.altura <= 3 and 0 <= self.inclinacion <= 75
                and 30 <= self.fov <= 120):
            raise ValueError('Revisa altura_m, inclinacion_deg y fov_horizontal_deg.')
        self.imagen = None
        self.marcada = None
        self.recibida = float('-inf')
        self.proyector = None
        self.anclaje = None
        self.mapa = None
        self.odometria = None
        self.pose = None
        self.pose_anterior = None
        self.proxima_referencia = float('-inf')
        self.estado_referencia = ''
        self.cantidad = 0
        self.salida = self.create_publisher(Image, '/anda/camara/marcas', IMAGEN_RECIENTE)
        self.mascara = self.create_publisher(Image, '/anda/camara/mascara_piso', IMAGEN_RECIENTE)
        self.salida_odom = self.create_publisher(Odometry, '/anda/camara/odom', 10)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(Image, ENTRADA_RGB, self.recibir, IMAGEN_RECIENTE)
        self.create_service(Trigger, '/anda/camara/tomar_referencia', self.tomar_referencia)

    def reciente(self):
        return monotonic() - self.recibida < 1.0

    def tomar_referencia(self, _solicitud, respuesta):
        if not self.reciente():
            respuesta.message = 'Espera una imagen en vivo.'
            return respuesta
        respuesta.success = self.iniciar_referencia()
        respuesta.message = self.estado_referencia or 'Marcas ancladas y odometría reiniciada.'
        self.proxima_referencia = monotonic() + INTERVALO_REFERENCIA
        return respuesta

    def iniciar_referencia(self):
        try:
            referencia = referencia_piso(self.imagen)
            corredor = self.geometria == 'corredor'
            piso, contornos = self.proyector.preparar(
                self.imagen, referencia, generar_contornos=corredor)
            self.anclaje = AnclajeVisual(
                self.imagen, referencia, piso, contornos if corredor else None, clahe=self.clahe)
        except ValueError as error:
            self.estado_referencia = str(error)
            return False
        self.estado_referencia = ''
        plano = self.odometria.piso_desde_imagen
        self.mapa = (RadialCamara(plano, self.configuracion_radial, **self.ajustes_radiales)
                     if self.geometria == 'radial' else MapaMarcas(plano, contornos))
        self.pose = self.pose_anterior = None
        return True

    def publicar_odom(self, sello):
        observacion = self.anclaje.observacion
        self.pose = self.odometria.estimar(observacion) if observacion is not None else None
        if self.pose is None:
            self.pose_anterior = None
            return

        odom = Odometry(child_frame_id=MARCO_OPTICO)
        odom.header.frame_id = MARCO_ODOM
        odom.header.stamp = sello
        x, y, z = (float(v) for v in self.pose.posicion)
        odom.pose.pose.position.x, odom.pose.pose.position.y, odom.pose.pose.position.z = x, y, z
        qx, qy, qz, qw = (float(v) for v in self.pose.cuaternion())
        odom.pose.pose.orientation = Quaternion(x=qx, y=qy, z=qz, w=qw)
        sello_ns = sello.sec * 1_000_000_000 + sello.nanosec
        calidad_velocidad = 1e3
        if observacion.continua and self.pose_anterior is not None:
            instante, previa = self.pose_anterior
            dt = (sello_ns - instante) * 1e-9
            if 0 < dt <= INTERVALO_REFERENCIA:
                lineal, angular = self.pose.velocidad_desde(previa, dt)
                odom.twist.twist.linear = Vector3(x=float(lineal[0]), y=float(lineal[1]),
                                                 z=float(lineal[2]))
                odom.twist.twist.angular = Vector3(x=float(angular[0]), y=float(angular[1]),
                                                  z=float(angular[2]))
                calidad_velocidad = 0.25
        # Varianzas heurísticas: evitan tratar una lectura monocular como exacta.
        for i, varianza in enumerate((0.04, 0.04, 0.09, 0.04, 0.04, 0.04)):
            odom.pose.covariance[i * 7] = varianza
            odom.twist.covariance[i * 7] = calidad_velocidad
        self.pose_anterior = sello_ns, self.pose
        self.salida_odom.publish(odom)

        tf = TransformStamped(header=odom.header, child_frame_id=MARCO_OPTICO)
        tf.transform.translation = Vector3(x=x, y=y, z=z)
        tf.transform.rotation = odom.pose.pose.orientation
        self.tf.sendTransform(tf)

    def recibir(self, msg):
        ancho, alto = msg.width, msg.height
        if (msg.encoding not in ('rgb8', 'bgr8') or min(ancho, alto) < 64
                or msg.step < ancho * 3 or len(msg.data) != alto * msg.step):
            self.get_logger().warning('Se esperaba una imagen rgb8 o bgr8 válida.',
                                      throttle_duration_sec=5.0)
            return
        imagen = np.frombuffer(msg.data, dtype=np.uint8).reshape(alto, msg.step)
        imagen = imagen[:, :ancho * 3].reshape(alto, ancho, 3)
        if msg.encoding == 'bgr8':
            imagen = imagen[..., ::-1]
        if self.imagen is None or self.imagen.shape != imagen.shape:
            self.proyector = PisoRGB(ancho, alto, self.altura, self.inclinacion, self.fov)
            self.odometria = OdometriaVisual(self.proyector.plano, self.altura, self.inclinacion)
            self.anclaje = None
            self.mapa = None
            self.pose = self.pose_anterior = None
            self.proxima_referencia = float('-inf')
        anterior = self.recibida
        self.imagen = imagen
        self.recibida = monotonic()
        muestrear = self.recibida >= self.proxima_referencia
        if muestrear:
            # Mantiene la fase de 500 ms aunque el fotograma llegue un poco tarde.
            siguiente = self.proxima_referencia + INTERVALO_REFERENCIA
            self.proxima_referencia = (siguiente if siguiente > self.recibida
                                       else self.recibida + INTERVALO_REFERENCIA)
        if self.anclaje is not None and self.recibida - anterior > INTERVALO_REFERENCIA:
            self.anclaje.interrumpir()
        if muestrear and self.anclaje is None and self.referencia_automatica:
            self.iniciar_referencia()
        if self.anclaje is None:
            self.marcada, mascara, self.cantidad = imagen, np.zeros((alto, ancho), np.uint8), 0
        else:
            mascara = self.anclaje.seguir_imagen(imagen)
            self.publicar_odom(msg.header.stamp)
            if self.geometria == 'radial':
                if self.anclaje.localizado and muestrear:
                    mascara = self.actualizar_piso(imagen, mascara)
                self.marcada, self.cantidad = self.mapa.dibujar(
                    imagen, mascara, self.anclaje.matriz, self.pose, self.recibida)
            elif not self.anclaje.localizado:
                self.marcada, self.cantidad = imagen, 0
            else:
                if self.pose is not None:
                    self.mapa.posicion = self.pose.posicion[:2]
                if muestrear:
                    mascara = self.actualizar_piso(imagen, mascara)
                self.marcada, self.cantidad = self.mapa.dibujar(
                    imagen, mascara, self.anclaje.matriz)
        self.salida.publish(Image(header=msg.header, width=ancho, height=alto,
                                  encoding='rgb8', step=ancho * 3,
                                  data=self.marcada.tobytes()))
        self.mascara.publish(Image(header=msg.header, width=ancho, height=alto,
                                   encoding='mono8', step=ancho,
                                   data=mascara.tobytes()))

    def actualizar_piso(self, imagen, mascara):
        if self.pose is not None:
            observado = self.mapa.ampliar(self.anclaje.candidata, self.anclaje.matriz, self.pose)
            if cv2.countNonZero(observado) >= 100:
                mascara = cv2.bitwise_or(mascara, observado)
                self.anclaje.incorporar_piso(mascara)
        try:
            referencia = referencia_piso(imagen, mascara)
        except ValueError:
            return mascara
        self.anclaje.referencia = tuple(
            0.75 * anterior + 0.25 * nuevo
            for anterior, nuevo in zip(self.anclaje.referencia, referencia))
        return mascara


def main():
    cv2.setNumThreads(1)
    rclpy.init()
    nodo = None
    try:
        nodo = Camara()
        if nodo.visor:
            from .visor_camara import mostrar

            mostrar(nodo)
        else:
            rclpy.spin(nodo)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if nodo is not None:
            nodo.destroy_node()
        rclpy.try_shutdown()
