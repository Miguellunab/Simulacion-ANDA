"""Publica pose, RGB y primer impacto de cada rayo en la escena elegida."""

from itertools import product
from math import cos, hypot, isfinite, radians, sin

from builtin_interfaces.msg import Time as Sello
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

from .ajustes import CABEZA, POSE, VISTA, declarar
from .ejecucion import ejecutar
from .geometria import (
    CLOUD_DTYPE, CLOUD_FIELDS, MARCAS, ODOM, OPTICAL, REINICIO_SEGUIMIENTO, RUMBO,
    SUELO, VIGENCIA_MARCAS_NS, rotar, xyz,
)
from .movimiento import (
    ALTURA_MAXIMA_GAFAS, MANDO_MARCHA, POSICIONES_INICIALES, Oscilacion, avanzar,
    paso_desde_mirada,
)
from .mundos import ALTURA_SUELO, CAJAS, FONDO, JUNTAS_PISO, PAVIMENTO, pavimento
from .proyeccion import PlanoImagen, VistaGafas


LINK = 'glasses_link'
CAMARA = PlanoImagen(256, 152, 255 / 1.76, 151 / 1.04)
ESQUINAS = np.array(list(product((False, True), repeat=3)))
MANDO_VIGENTE_NS = 200_000_000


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
        forma = distancias[region].shape
        entrada = np.full(forma, -np.inf)
        salida = np.full(forma, np.inf)
        for bajo, alto, origen_eje, inverso, paralelo in zip(
                caja.minimo, caja.maximo, origen, inversos, paralelos):
            inverso = inverso[region]
            paralelo = paralelo[region]
            a = (bajo - origen_eje) * inverso
            b = (alto - origen_eje) * inverso
            dentro = bajo <= origen_eje <= alto
            cerca = np.where(paralelo, -np.inf if dentro else np.inf, np.minimum(a, b))
            lejos = np.where(paralelo, np.inf if dentro else -np.inf, np.maximum(a, b))
            np.maximum(entrada, cerca, out=entrada)
            np.minimum(salida, lejos, out=salida)
        distancia = np.where(entrada >= 0, entrada, salida)
        visible = ((entrada <= salida) & (distancia >= 0.15)
                   & (distancia <= 9.0) & (distancia <= distancias[region]))
        indices = visible if isinstance(region, slice) else region[visible]
        distancias[indices] = distancia[visible]
        objetos[indices] = i
    return distancias, objetos


def orientacion(pitch, yaw, roll):
    cp, sp = cos(pitch / 2), sin(pitch / 2)
    cy, sy = cos(yaw / 2), sin(yaw / 2)
    cr, sr = cos(roll / 2), sin(roll / 2)
    return Quaternion(x=cy * cp * sr - sy * sp * cr, y=cy * sp * cr + sy * cp * sr,
                      z=sy * cp * cr - cy * sp * sr, w=cy * cp * cr + sy * sp * sr)


def pose_gafas(x, y, altura, inclinacion, rumbo, alabeo=0.0, marco=LINK):
    pose = TransformStamped(header=Header(frame_id=ODOM), child_frame_id=marco)
    pose.transform.translation = Vector3(x=x, y=y, z=ALTURA_SUELO + altura)
    pose.transform.rotation = orientacion(radians(inclinacion), radians(rumbo), radians(alabeo))
    return pose


def imagen_rgb(plano, pixeles, cabecera):
    return Image(header=cabecera, height=plano.alto, width=plano.ancho, encoding='rgb8',
                 step=plano.ancho * 3, data=pixeles.tobytes())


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
        juntas = figura('piso', 0, Marker.LINE_LIST, JUNTAS_PISO)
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
        for ajustes in (POSE, CABEZA, VISTA):
            declarar(self, ajustes)
        self.declare_parameter('mostrar_marco', True)
        self.declare_parameter('escenario', 'interior')
        self.declare_parameter('tracking', True)
        self.declare_parameter('reinicio', 0)
        self.escenario = None
        self.pose_anterior = None
        self.captura = None
        self.mando = None
        self.reinicio = None
        self.tracking = None
        self.oscilacion = Oscilacion()
        self.marcas = []
        self.corte = None
        self.optica_pov = None
        self.pov_anterior = None
        self.paso_anterior = self.get_clock().now()
        self.rayos = CAMARA.rayos()
        self.rayos_link = self.rayos[:, [2, 0, 1]] * [1, -1, -1]
        self.pixeles_camara = np.arange(CAMARA.ancho * CAMARA.alto).reshape(CAMARA.alto, CAMARA.ancho)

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
        self.pov = self.create_publisher(Image, '/anda/sim/gafas/image_raw', qos_profile_sensor_data)
        estatico = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.escena = self.create_publisher(MarkerArray, '/anda/sim/escena', estatico)
        self.aviso_reinicio = self.create_publisher(Sello, REINICIO_SEGUIMIENTO, estatico)
        self.create_subscription(MarkerArray, MARCAS, self.recibir_marcas, estatico)
        self.create_subscription(TwistStamped, MANDO_MARCHA, self.recibir_marcha, 1)
        self.create_timer(0.10, self.publicar)
        self.create_timer(0.033, self.publicar_pose)
        self.create_timer(0.05, self.publicar_pov)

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
            rgb[piso[juntas]] = JUNTAS_PISO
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
        tracking = self.get_parameter('tracking').value
        if cambio or reinicio != self.reinicio:
            x, y, self.rumbo_inicial = POSICIONES_INICIALES[escenario]
            self.posicion = (x, y)
            self.mando = None
            self.oscilacion = Oscilacion()
        if cambio or reinicio != self.reinicio or tracking != self.tracking:
            self.corte = self.get_clock().now()
            self.marcas = []
            self.aviso_reinicio.publish(self.corte.to_msg())
        self.reinicio, self.tracking = reinicio, tracking

    def recibir_marcha(self, mensaje):
        avance, lateral = mensaje.twist.linear.x, mensaje.twist.linear.y
        if isfinite(avance) and isfinite(lateral):
            sello = Time.from_msg(mensaje.header.stamp, clock_type=self.get_clock().clock_type)
            self.mando = (sello, max(-1.0, min(1.0, avance)), max(-1.0, min(1.0, lateral)))

    def estado_base(self):
        altura, inclinacion, giro = (p.value for p in self.get_parameters(list(POSE)))
        return (*self.posicion, altura, inclinacion, self.rumbo_inicial + giro)

    def estado_pose(self):
        x, y, altura, inclinacion, rumbo = self.estado_base()
        ajustes = {p.name: p.value for p in self.get_parameters(list(CABEZA))}
        lateral, vertical, pitch, yaw, roll = self.oscilacion.desplazamiento(ajustes)
        angulo = radians(rumbo)
        return (x - lateral * sin(angulo), y + lateral * cos(angulo), altura + vertical,
                inclinacion + pitch, rumbo + yaw, roll)

    def publicar(self):
        self.sincronizar_escena()
        if not self.tracking:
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
        rumbo = pose_gafas(*self.estado_base(), marco=RUMBO)
        rumbo.header.stamp = sello
        self.tf.sendTransform([pose, rumbo])
        self.nube.publish(nube)
        self.info.publish(info)
        self.imagen.publish(imagen)

    def publicar_pose(self):
        self.sincronizar_escena()
        ahora = self.get_clock().now()
        transcurrido = max(0.0, min(0.10, (ahora - self.paso_anterior).nanoseconds / 1e9))
        self.paso_anterior = ahora
        anterior = self.posicion
        if self.mando is not None:
            sello, avance, lateral = self.mando
            if (avance or lateral) and 0 <= (ahora - sello).nanoseconds < MANDO_VIGENTE_NS:
                giro = self.get_parameter('giro_deg').value
                paso = paso_desde_mirada(avance, lateral, radians(self.rumbo_inicial + giro),
                                         transcurrido)
                self.posicion = avanzar(self.posicion, paso, self.cajas[0], self.obstaculos)
        recorrido = hypot(self.posicion[0] - anterior[0], self.posicion[1] - anterior[1])
        self.oscilacion.avanzar(recorrido, transcurrido, self.get_parameter('temblor_hz').value)
        if self.tracking:
            pose = pose_gafas(*self.estado_pose())
            pose.header.stamp = ahora.to_msg()
            self.tf.sendTransform(pose)

    def renderizar(self, pose, plano, rayos, pixeles):
        origen = xyz(pose.transform.translation)
        rotacion = rotar(np.eye(3), pose.transform.rotation)
        rayos_mundo = np.einsum('ij,jk->ik', rayos, rotacion)
        regiones = plano.regiones(origen, rotacion, self.vertices, pixeles)
        distancias, objetos = impactos(origen, rayos_mundo, self.cajas, regiones)
        validos = objetos >= 0
        mundo = origen + rayos_mundo[validos] * distancias[validos, None]
        rgb, clases = self.color_y_clase(objetos[validos], mundo)
        imagen = np.empty((len(objetos), 3), dtype=np.uint8)
        imagen[:] = FONDO
        imagen[validos] = rgb
        return imagen, validos, distancias[validos], mundo, clases, rgb

    def capturar(self, *estado):
        pose = pose_gafas(*estado)
        imagen, validos, distancias, _, clases, rgb = self.renderizar(
            pose, CAMARA, self.rayos_link, self.pixeles_camara)
        puntos = self.rayos[validos] * distancias[:, None]
        datos = np.empty(len(puntos), dtype=CLOUD_DTYPE)
        datos['x'], datos['y'], datos['z'] = puntos.T
        datos['label'] = clases
        r, g, b = rgb.astype(np.uint32).T
        datos['rgb'] = (r << 16) | (g << 8) | b
        cabecera = Header(frame_id=OPTICAL)
        nube = create_cloud(cabecera, CLOUD_FIELDS, datos)
        fx, fy, cx, cy = CAMARA.fx, CAMARA.fy, CAMARA.cx, CAMARA.cy
        info = CameraInfo(
            header=cabecera, height=CAMARA.alto, width=CAMARA.ancho, distortion_model='plumb_bob',
            d=[0.0] * 5, k=[fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0],
            r=[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            p=[fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0],
        )
        return pose, nube, info, imagen_rgb(CAMARA, imagen, cabecera)

    def recibir_marcas(self, mensaje):
        if not self.tracking:
            return
        marcas = []
        ahora = self.get_clock().now()
        for marca in mensaje.markers:
            if marca.action != Marker.ADD or len(marca.points) != 2:
                continue
            sello = Time.from_msg(marca.header.stamp, clock_type=ahora.clock_type)
            if sello >= self.corte:
                caducidad = sello.nanoseconds + VIGENCIA_MARCAS_NS
                extremos = np.array([(p.x, p.y) for p in marca.points])
                marcas.append((caducidad, (extremos, marca.color.a, marca.scale.x)))
        self.marcas = marcas

    def publicar_pov(self):
        self.sincronizar_escena()
        if not self.pov.get_subscription_count():
            return
        fov, proyeccion, opacidad = (p.value for p in self.get_parameters(list(VISTA)))
        if self.optica_pov != (fov, proyeccion):
            self.vista = VistaGafas(fov, proyeccion)
            self.optica_pov = (fov, proyeccion)
            self.pov_anterior = None
        estado = (self.escenario, *self.estado_pose())
        vista = self.vista
        if estado != self.pov_anterior:
            pose = pose_gafas(*estado[1:])
            fondo, validos, _, mundo, clases, _ = self.renderizar(
                pose, vista.plano, vista.rayos, vista.pixeles)
            piso = clases == SUELO
            self.fondo_pov = fondo, np.flatnonzero(validos)[piso], mundo[piso]
            self.pov_anterior = estado
        ahora = self.get_clock().now()
        marcas = [marca for vence, marca in self.marcas if vence > ahora.nanoseconds]
        imagen = vista.componer(*self.fondo_pov, marcas, opacidad / 100,
                                self.get_parameter('mostrar_marco').value)
        self.pov.publish(imagen_rgb(vista.plano, imagen, Header(
            stamp=ahora.to_msg(), frame_id=OPTICAL)))


def main():
    ejecutar(Escena)
