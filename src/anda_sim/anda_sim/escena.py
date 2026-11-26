"""Publica pose, RGB y primer impacto de cada rayo en la escena elegida."""

from itertools import product
from math import cos, isfinite, radians, sin

from geometry_msgs.msg import Point, Quaternion, TransformStamped, TwistStamped, Vector3
import numpy as np
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud
from std_msgs.msg import Header
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from .ejecucion import ejecutar
from .geometria import CLOUD_DTYPE, CLOUD_FIELDS, ODOM, OPTICAL, SUELO, rotar, xyz
from .movimiento import (
    ALTURA_MAXIMA_GAFAS, MANDO_MARCHA, POSICIONES_INICIALES, avanzar, paso_desde_mirada,
)
from .mundos import ALTURA_SUELO, CAJAS, FONDO, PAVIMENTO, pavimento


LINK = 'glasses_link'
ANCHO, ALTO = 256, 152
FX, FY = (ANCHO - 1) / 1.76, (ALTO - 1) / 1.04
CX, CY = (ANCHO - 1) / 2, (ALTO - 1) / 2
PIXEL = np.arange(ANCHO * ALTO).reshape(ALTO, ANCHO)
ESQUINAS = np.array(list(product((False, True), repeat=3)))
POSE_INICIAL = {'altura_m': 1.65, 'inclinacion_deg': 32.0, 'giro_deg': 0.0}
MANDO_VIGENTE_NS = 200_000_000


def rayos_opticos():
    u, v = np.meshgrid((np.arange(ANCHO) - CX) / FX, (np.arange(ALTO) - CY) / FY)
    rayos = np.stack((u.ravel(), v.ravel(), np.ones(u.size)), axis=1)
    return rayos / np.linalg.norm(rayos, axis=1, keepdims=True)


def regiones_de_imagen(origen, rotacion, vertices):
    """Limita cada caja a los píxeles que podría ocupar en el plano de imagen."""
    local = (vertices - origen) @ rotacion.T
    regiones = []
    for caja in local:
        profundidad = caja[:, 0]
        if np.all(profundidad <= 0):
            regiones.append(None)
            continue
        if np.any(profundidad <= 0.10):
            regiones.append(slice(None))
            continue
        u = CX - FX * caja[:, 1] / profundidad
        v = CY - FY * caja[:, 2] / profundidad
        x0, y0 = np.maximum(np.floor([u.min(), v.min()]).astype(int) - 1, 0)
        x1, y1 = np.minimum(np.ceil([u.max(), v.max()]).astype(int) + 2, [ANCHO, ALTO])
        regiones.append(PIXEL[y0:y1, x0:x1].ravel() if x0 < x1 and y0 < y1 else None)
    return regiones


def impactos(origen, rayos, cajas, regiones):
    """Prueba las caras de cada caja y conserva la primera intersección."""
    distancias = np.full(len(rayos), np.inf)
    objetos = np.full(len(rayos), -1, dtype=int)
    paralelos = [np.abs(eje) < 1e-10 for eje in rayos.T]
    inversos = [np.divide(1.0, eje, out=np.zeros_like(eje), where=~p)
                for eje, p in zip(rayos.T, paralelos)]
    for i, (caja, region) in enumerate(zip(cajas, regiones)):
        if region is None:
            continue
        cercas, lejos = [], []
        for bajo, alto, origen_eje, inverso, paralelo in zip(
                caja.minimo, caja.maximo, origen, inversos, paralelos):
            inverso = inverso[region]
            paralelo = paralelo[region]
            a = (bajo - origen_eje) * inverso
            b = (alto - origen_eje) * inverso
            dentro = bajo <= origen_eje <= alto
            cercas.append(np.where(paralelo, -np.inf if dentro else np.inf, np.minimum(a, b)))
            lejos.append(np.where(paralelo, np.inf if dentro else -np.inf, np.maximum(a, b)))
        entrada = np.maximum.reduce(cercas)
        salida = np.minimum.reduce(lejos)
        distancia = np.where(entrada >= 0, entrada, salida)
        visible = ((entrada <= salida) & (distancia >= 0.15)
                   & (distancia <= 9.0) & (distancia <= distancias[region]))
        indices = visible if isinstance(region, slice) else region[visible]
        distancias[indices] = distancia[visible]
        objetos[indices] = i
    return distancias, objetos


def orientacion(pitch, yaw):
    cp, sp = cos(pitch / 2), sin(pitch / 2)
    cy, sy = cos(yaw / 2), sin(yaw / 2)
    return Quaternion(x=-sp * sy, y=sp * cy, z=cp * sy, w=cp * cy)


def pose_gafas(x, y, altura, inclinacion, rumbo):
    pose = TransformStamped(header=Header(frame_id=ODOM), child_frame_id=LINK)
    pose.transform.translation = Vector3(x=x, y=y, z=ALTURA_SUELO + altura)
    pose.transform.rotation = orientacion(radians(inclinacion), radians(rumbo))
    return pose


def figura(ns, i, tipo, color):
    marcador = Marker(header=Header(frame_id=ODOM), ns=ns, id=i, type=tipo)
    marcador.pose.orientation.w = 1.0
    marcador.color.r, marcador.color.g, marcador.color.b = [canal / 255 for canal in color]
    marcador.color.a = 1.0
    return marcador


def marcadores_escena(escenario, cajas):
    objetos = [Marker(header=Header(frame_id=ODOM), action=Marker.DELETEALL)]
    for i, caja in enumerate(cajas):
        centro = (np.array(caja.minimo) + caja.maximo) / 2
        tamano = np.array(caja.maximo) - caja.minimo
        if i == 0 and escenario == 'exterior':
            # Separa las mallas solo en RViz. Los rayos conservan un piso común.
            centro[2] -= 0.015
            tamano[2] -= 0.03
        marcador = figura('escena', i, Marker.CUBE, caja.color)
        marcador.pose.position = Point(x=float(centro[0]), y=float(centro[1]), z=float(centro[2]))
        marcador.scale = Vector3(x=float(tamano[0]), y=float(tamano[1]), z=float(tamano[2]))
        objetos.append(marcador)

    if escenario == 'interior':
        juntas = figura('piso', 0, Marker.LINE_LIST, (173, 181, 179))
        juntas.scale.x = 0.012
        z = ALTURA_SUELO + 0.003
        for x in np.arange(-1.8, 11.8, 0.60):
            juntas.points.extend([Point(x=x, y=-4.8, z=z), Point(x=x, y=4.66, z=z)])
        for y in np.arange(-4.8, 4.6, 0.60):
            juntas.points.extend([Point(x=-2.2, y=y, z=z), Point(x=11.85, y=y, z=z)])
        objetos.append(juntas)
    else:
        suelo = figura('piso', 0, Marker.TRIANGLE_LIST, PAVIMENTO)
        suelo.scale = Vector3(x=1.0, y=1.0, z=1.0)
        suelo.points = [Point(x=x, y=y, z=ALTURA_SUELO + 0.005)
                        for x, y in pavimento().triangulos()]
        objetos.append(suelo)
    return MarkerArray(markers=objetos)


class Escena(Node):
    def __init__(self):
        super().__init__('anda_escena')
        for parametro, valor in POSE_INICIAL.items():
            self.declare_parameter(parametro, valor)
        self.declare_parameter('escenario', 'interior')
        self.declare_parameter('tracking', True)
        self.declare_parameter('reinicio', 0)
        self.escenario = None
        self.pose_anterior = None
        self.captura = None
        self.mando = None
        self.reinicio = None
        self.paso_anterior = self.get_clock().now()
        self.rayos = rayos_opticos()
        self.rayos_link = self.rayos[:, [2, 0, 1]] * [1, -1, -1]

        self.tf = TransformBroadcaster(self)
        self.tf_estatico = StaticTransformBroadcaster(self)
        optico = TransformStamped(
            header=Header(stamp=self.get_clock().now().to_msg(), frame_id=LINK),
            child_frame_id=OPTICAL,
        )
        optico.transform.rotation = Quaternion(x=-0.5, y=0.5, z=-0.5, w=0.5)
        self.tf_estatico.sendTransform(optico)

        self.nube = self.create_publisher(PointCloud2, '/anda/sensor/nube', qos_profile_sensor_data)
        self.imagen = self.create_publisher(Image, '/anda/sim/camara/image_raw', 1)
        self.info = self.create_publisher(CameraInfo, '/anda/sim/camara/camera_info', 1)
        estatico = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.escena = self.create_publisher(MarkerArray, '/anda/sim/escena', estatico)
        self.create_subscription(TwistStamped, MANDO_MARCHA, self.recibir_marcha, 1)
        self.create_timer(0.10, self.publicar)
        self.create_timer(0.033, self.publicar_pose)

    def cambiar_escena(self, nombre):
        self.escenario = nombre
        self.cajas = CAJAS[nombre]
        # Incluye las cajas que puede alcanzar el cuerpo con las gafas a su altura máxima.
        techo = ALTURA_SUELO + ALTURA_MAXIMA_GAFAS
        self.obstaculos = tuple(caja for caja in self.cajas[1:]
                                if caja.minimo[2] < techo and caja.maximo[2] > ALTURA_SUELO)
        self.clases = np.array([caja.clase for caja in self.cajas], dtype=np.uint32)
        self.colores = np.array([caja.color for caja in self.cajas], dtype=np.uint8)
        bajos = np.array([caja.minimo for caja in self.cajas])
        altos = np.array([caja.maximo for caja in self.cajas])
        self.vertices = np.where(ESQUINAS, altos[:, None, :], bajos[:, None, :])
        self.escena.publish(marcadores_escena(nombre, self.cajas))
        self.get_logger().info(f'Escenario activo: {nombre}.')

    def color_y_clase(self, objetos, puntos):
        clases = self.clases[objetos].copy()
        rgb = self.colores[objetos].copy()
        superficie = (objetos == 0) & np.isclose(puntos[:, 2], ALTURA_SUELO)
        clases[(objetos == 0) & ~superficie] = 0
        piso = np.flatnonzero(superficie)
        xy = puntos[piso, :2]
        if self.escenario == 'interior':
            fraccion = xy - np.round(xy / 0.60) * 0.60
            juntas = np.any(np.abs(fraccion) < 0.012, axis=1)
            rgb[piso[juntas]] = (173, 181, 179)
        else:
            camino = pavimento().contiene(xy)
            clases[piso[camino]] = SUELO
            rgb[piso[camino]] = PAVIMENTO
            # Variación leve, anclada en el mundo, para la imagen de la cámara.
            textura = (4 * np.sin(xy[:, 0] * 48) * np.sin(xy[:, 1] * 36)).astype(np.int16)
            rgb[piso] = np.clip(rgb[piso] + textura[:, None], 0, 255)
        return rgb, clases

    def sincronizar_escena(self):
        escenario = self.get_parameter('escenario').value
        if escenario not in CAJAS:
            escenario = 'interior'
        cambio = escenario != self.escenario
        if cambio:
            self.cambiar_escena(escenario)
        reinicio = self.get_parameter('reinicio').value
        if cambio or reinicio != self.reinicio:
            x, y, self.rumbo_inicial = POSICIONES_INICIALES[escenario]
            self.posicion = (x, y)
            self.mando = None
            self.reinicio = reinicio

    def recibir_marcha(self, mensaje):
        avance, lateral = mensaje.twist.linear.x, mensaje.twist.linear.y
        if isfinite(avance) and isfinite(lateral):
            sello = Time.from_msg(mensaje.header.stamp, clock_type=self.get_clock().clock_type)
            self.mando = (sello, max(-1.0, min(1.0, avance)), max(-1.0, min(1.0, lateral)))

    def estado_pose(self):
        altura, inclinacion, giro = (p.value for p in self.get_parameters(list(POSE_INICIAL)))
        return (*self.posicion, altura, inclinacion, self.rumbo_inicial + giro)

    def publicar(self):
        self.sincronizar_escena()
        if not self.get_parameter('tracking').value:
            return

        estado = (self.escenario, *self.estado_pose())
        if estado != self.pose_anterior:
            self.captura = self.capturar(*estado[1:])
            self.pose_anterior = estado

        # La pose y todos los mensajes comparten el sello de la captura sintética.
        # Al estar quieto se reutiliza la geometría, con la pose aún vigente.
        sello = self.get_clock().now().to_msg()
        pose, nube, info, imagen = self.captura
        for mensaje in self.captura:
            mensaje.header.stamp = sello
        self.tf.sendTransform(pose)
        self.nube.publish(nube)
        self.info.publish(info)
        self.imagen.publish(imagen)

    def publicar_pose(self):
        self.sincronizar_escena()
        ahora = self.get_clock().now()
        transcurrido = (ahora - self.paso_anterior).nanoseconds / 1e9
        self.paso_anterior = ahora
        if self.mando is not None:
            sello, avance, lateral = self.mando
            if (avance or lateral) and 0 <= (ahora - sello).nanoseconds < MANDO_VIGENTE_NS:
                giro = self.get_parameter('giro_deg').value
                paso = paso_desde_mirada(avance, lateral, radians(self.rumbo_inicial + giro),
                                         max(0.0, min(0.10, transcurrido)))
                self.posicion = avanzar(self.posicion, paso, self.cajas[0], self.obstaculos)
        if self.captura is not None and self.get_parameter('tracking').value:
            pose = pose_gafas(*self.estado_pose())
            pose.header.stamp = ahora.to_msg()
            self.tf.sendTransform(pose)

    def capturar(self, x, y, altura, inclinacion, rumbo):
        pose = pose_gafas(x, y, altura, inclinacion, rumbo)
        origen = xyz(pose.transform.translation)
        rotacion = rotar(np.eye(3), pose.transform.rotation)
        rayos_mundo = np.einsum('ij,jk->ik', self.rayos_link, rotacion)
        regiones = regiones_de_imagen(origen, rotacion, self.vertices)
        distancias, objetos = impactos(origen, rayos_mundo, self.cajas, regiones)
        validos = objetos >= 0
        puntos = self.rayos[validos] * distancias[validos, None]
        mundo = origen + rayos_mundo[validos] * distancias[validos, None]
        rgb, clases = self.color_y_clase(objetos[validos], mundo)
        datos = np.empty(len(puntos), dtype=CLOUD_DTYPE)
        datos['x'], datos['y'], datos['z'] = puntos.T
        datos['label'] = clases
        r, g, b = rgb.astype(np.uint32).T
        datos['rgb'] = (r << 16) | (g << 8) | b
        imagen = np.empty((len(objetos), 3), dtype=np.uint8)
        imagen[:] = FONDO
        imagen[validos] = rgb

        cabecera = Header(frame_id=OPTICAL)
        nube = create_cloud(cabecera, CLOUD_FIELDS, datos)
        info = CameraInfo(
            header=cabecera, height=ALTO, width=ANCHO, distortion_model='plumb_bob',
            d=[0.0] * 5, k=[FX, 0.0, CX, 0.0, FY, CY, 0.0, 0.0, 1.0],
            r=[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            p=[FX, 0.0, CX, 0.0, 0.0, FY, CY, 0.0, 0.0, 0.0, 1.0, 0.0],
        )
        rgb = Image(
            header=cabecera, height=ALTO, width=ANCHO, encoding='rgb8',
            step=ANCHO * 3, data=imagen.tobytes(),
        )
        return pose, nube, info, rgb


def main():
    ejecutar(Escena)
