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
from rcl_interfaces.msg import SetParametersResult
from std_msgs.msg import Header, String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from .ajustes import CABEZA, CAMARAS, POSE, SENSORES, VISTA, declarar, leer
from .evaluacion import AuditorMarcas, error_pose
from .ejecucion import ejecutar
from .geometria import (
    CLOUD_DTYPE, CLOUD_FIELDS, ELEVACION_RVIZ, ETIQUETAS, IDEAL_DTYPE, IDEAL_FIELDS, MARCAS,
    METRICAS_SENSOR, MUNDO_REAL, NUBE, NUBE_IDEAL, ODOM, OPTICAL, OPTICAL_REAL,
    OBSTACULO, POSE_CAPTURA, REINICIO_SEGUIMIENTO, SUELO, rotar, xyz,
)
from .movimiento import (
    ALTURA_MAXIMA_GAFAS, MANDO_MARCHA, POSICIONES_INICIALES, Oscilacion, avanzar,
    paso_desde_mirada,
)
from .mundos import (
    ALTURA_SUELO, CAJAS, FONDO, JUNTAS_PISO, PAVIMENTO, altura_terreno, pavimento,
)
from .proyeccion import PlanoImagen, VistaGafas
from .sensores import Sensores
from .telemetria import publicar_json, sello_ns


LINK = 'glasses_link'
LINK_REAL = 'glasses_link_real'
CAMARA = PlanoImagen(256, 152, 255 / 1.76, 151 / 1.04)
ESQUINAS = np.array(list(product((False, True), repeat=3)))
MANDO_VIGENTE_NS = 200_000_000
ROTACION_OPTICA = Quaternion(x=-0.5, y=0.5, z=-0.5, w=0.5)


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
            inv_r = inverso[region]
            par_r = paralelo[region]
            a = (bajo - origen_eje) * inv_r
            b = (alto - origen_eje) * inv_r
            if par_r.any():
                dentro = bajo <= origen_eje <= alto
                cerca = np.where(par_r, -np.inf if dentro else np.inf, np.minimum(a, b))
                lejos = np.where(par_r, np.inf if dentro else -np.inf, np.maximum(a, b))
            else:
                cerca = np.minimum(a, b)
                lejos = np.maximum(a, b)
            np.maximum(entrada, cerca, out=entrada)
            np.minimum(salida, lejos, out=salida)
        if caja.pendiente:
            # Recorta la caja envolvente al semiespacio debajo de la rampa.
            origen_plano = origen[2] - caja.altura(origen[0])
            direccion = rayos[region, 2] - caja.pendiente * rayos[region, 0]
            no_paralelo = abs(direccion) > 1e-10
            corte = np.divide(-origen_plano, direccion, out=np.zeros_like(direccion),
                              where=no_paralelo)
            entrada = np.maximum(entrada, np.where(direccion < -1e-10, corte, -np.inf))
            salida = np.minimum(salida, np.where(direccion > 1e-10, corte, np.inf))
            salida[~no_paralelo & (origen_plano > 0)] = -np.inf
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


def pose_optica(pose):
    a, b = pose.transform.rotation, ROTACION_OPTICA
    va, vb = xyz(a), xyz(b)
    x, y, z = a.w * vb + b.w * va + np.cross(va, vb)
    resultado = TransformStamped(header=pose.header, child_frame_id=OPTICAL)
    resultado.transform.translation = pose.transform.translation
    resultado.transform.rotation = Quaternion(x=x, y=y, z=z, w=a.w * b.w - float(va @ vb))
    return resultado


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
        if caja.pendiente:
            marcador = figura('escena', i, Marker.TRIANGLE_LIST, caja.color)
            marcador.scale = Vector3(x=1.0, y=1.0, z=1.0)
            x0, y0, z0 = caja.minimo
            x1, y1, _ = caja.maximo
            vertices = [(x, y, z) for x in (x0, x1) for y in (y0, y1)
                        for z in (z0, caja.altura(x) + 0.003)]
            caras = ((1, 5, 7, 3), (0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6))
            for a, b, c, d in caras:
                marcador.points.extend(Point(x=vertices[k][0], y=vertices[k][1], z=vertices[k][2])
                                        for k in (a, b, c, a, c, d))
            objetos.append(marcador)
            continue
        marcador = figura('escena', i, Marker.CUBE, caja.color)
        marcador.pose.position = Point(x=float(centro[0]), y=float(centro[1]), z=float(centro[2]))
        marcador.scale = Vector3(x=float(tamano[0]), y=float(tamano[1]), z=float(tamano[2]))
        objetos.append(marcador)

    if escenario != 'exterior':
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
        for ajustes in (POSE, CABEZA, VISTA, SENSORES):
            declarar(self, ajustes)
        self.declare_parameter('mostrar_marco', True)
        self.declare_parameter('ocultar_oclusiones', True)
        self.declare_parameter('marcha_independiente', False)
        self.declare_parameter('escenario', 'interior')
        self.declare_parameter('tracking', True)
        self.declare_parameter('reinicio', 0)
        self.declare_parameter('camara', CAMARAS[0])
        self.declare_parameter('semilla', 42)
        self.add_on_set_parameters_callback(self.validar)
        if hasattr(self, 'add_post_set_parameters_callback'):
            self.add_post_set_parameters_callback(lambda _: setattr(self, '_params_sucios', True))
        self._params_sucios = True
        self.escenario = None
        self.pose_anterior = None
        self.captura = None
        self.mando = None
        self.reinicio = None
        self.config_sensor = None
        self.oscilacion = Oscilacion()
        self.marcas = {}
        self.corte = None
        self.optica_pov = None
        self.pov_anterior = None
        self.paso_anterior = self.get_clock().now()
        self.rayos = CAMARA.rayos()
        self.rayos_link = self.rayos[:, [2, 0, 1]] * [1, -1, -1]
        self.pixeles_camara = np.arange(CAMARA.ancho * CAMARA.alto).reshape(CAMARA.alto, CAMARA.ancho)

        self.tf = TransformBroadcaster(self)
        self.tf_estatico = StaticTransformBroadcaster(self)
        sello = self.get_clock().now().to_msg()
        union = TransformStamped(header=Header(stamp=sello, frame_id=ODOM),
                                 child_frame_id=MUNDO_REAL)
        union.transform.rotation.w = 1.0
        estaticas = [union]
        for enlace, optica in ((LINK, OPTICAL), (LINK_REAL, OPTICAL_REAL)):
            optico = TransformStamped(header=Header(stamp=sello, frame_id=enlace),
                                      child_frame_id=optica)
            optico.transform.rotation = ROTACION_OPTICA
            estaticas.append(optico)
        self.tf_estatico.sendTransform(estaticas)

        self.nube = self.create_publisher(PointCloud2, NUBE, qos_profile_sensor_data)
        self.ideal = self.create_publisher(PointCloud2, NUBE_IDEAL, qos_profile_sensor_data)
        self.pose_captura = self.create_publisher(TransformStamped, POSE_CAPTURA, 16)
        self.etiquetas = self.create_publisher(Image, ETIQUETAS, qos_profile_sensor_data)
        self.imagen = self.create_publisher(Image, '/anda/sim/camara/image_raw', qos_profile_sensor_data)
        self.info = self.create_publisher(
            CameraInfo, '/anda/sim/camara/camera_info', qos_profile_sensor_data)
        self.pov = self.create_publisher(Image, '/anda/sim/gafas/image_raw', qos_profile_sensor_data)
        self.metricas = self.create_publisher(String, METRICAS_SENSOR, 10)
        estatico = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.escena = self.create_publisher(MarkerArray, '/anda/sim/escena', estatico)
        self.aviso_reinicio = self.create_publisher(Sello, REINICIO_SEGUIMIENTO, estatico)
        self.sincronizar_escena()
        self.create_subscription(MarkerArray, MARCAS, self.recibir_marcas, estatico)
        self.create_subscription(TwistStamped, MANDO_MARCHA, self.recibir_marcha, 1)
        self.create_timer(0.01, self.publicar)
        self.create_timer(0.033, self.publicar_pose)
        self.create_timer(0.05, self.publicar_pov)
        self.create_timer(0.10, self.publicar_metricas)

    def validar(self, parametros):
        valido = all((p.name != 'camara' or p.value in CAMARAS)
                     and (p.name != 'semilla' or p.value >= 0) for p in parametros)
        if valido and not hasattr(self, 'add_post_set_parameters_callback'):
            self._params_sucios = True
        return SetParametersResult(successful=valido,
                                   reason='' if valido else 'Cámara o semilla fuera de rango.')

    def cambiar_escena(self, nombre):
        self.escenario = nombre
        self.cajas = CAJAS[nombre]
        # Incluye las cajas que puede alcanzar el cuerpo con las gafas a su altura máxima.
        techo = ALTURA_SUELO + ALTURA_MAXIMA_GAFAS
        self.obstaculos = tuple(caja for caja in self.cajas[1:]
                                if caja.clase != SUELO and caja.minimo[2] < techo
                                and caja.maximo[2] > ALTURA_SUELO)
        self.superficies_elevadas = tuple((i, caja) for i, caja in enumerate(self.cajas)
                                          if i and caja.clase == SUELO)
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
        for i, caja in self.superficies_elevadas:
            indices = objetos == i
            sup = np.isclose(puntos[indices, 2], caja.altura(puntos[indices, 0]))
            clases[indices] = np.where(sup, SUELO, OBSTACULO)
            superficie[indices] = sup
        piso = np.flatnonzero(superficie)
        xy = puntos[piso, :2]
        if self.escenario != 'exterior':
            fraccion = xy - np.round(xy / 0.60) * 0.60
            juntas = np.any(np.abs(fraccion) < 0.012, axis=1)
            rgb[piso[juntas]] = JUNTAS_PISO
        else:
            camino = pavimento().contiene(xy)
            clases[piso[camino]] = SUELO
            rgb[piso[camino]] = PAVIMENTO
            mezcla = self.ajustes_sensor['camuflaje_pct'] / 100
            cesped = piso[~camino]
            rgb[cesped] = np.round(rgb[cesped] * (1 - mezcla) + np.array(PAVIMENTO) * mezcla)
            # Variación leve, anclada en el mundo, para la imagen de la cámara.
            textura = (4 * np.sin(xy[:, 0] * 48) * np.sin(xy[:, 1] * 36)).astype(np.int16)
            rgb[piso] = np.clip(rgb[piso] + textura[:, None], 0, 255)
        return rgb, clases

    def sincronizar_escena(self):
        if not self._params_sucios:
            return
        self._params_sucios = False
        escenario = self.get_parameter('escenario').value
        if escenario not in CAJAS:
            escenario = 'interior'
        cambio = escenario != self.escenario
        if cambio:
            self.cambiar_escena(escenario)
        reinicio = self.get_parameter('reinicio').value
        camara, tracking, semilla = (p.value for p in self.get_parameters(
            ['camara', 'tracking', 'semilla']))
        self._pose_params = leer(self, POSE)
        self._cabeza_params = leer(self, CABEZA)
        self._vista_params = leer(self, VISTA)
        self._marcha_independiente = self.get_parameter('marcha_independiente').value
        self._ocultar_oclusiones = self.get_parameter('ocultar_oclusiones').value
        self._mostrar_marco = self.get_parameter('mostrar_marco').value
        ajustes = leer(self, SENSORES)
        config = (camara, tracking, semilla, ajustes)
        if cambio or reinicio != self.reinicio:
            x, y, self.rumbo_inicial = POSICIONES_INICIALES[escenario]
            self.posicion = (x, y)
            self.mando = None
            self.oscilacion = Oscilacion()
        if cambio or reinicio != self.reinicio or config != self.config_sensor:
            self.corte = self.get_clock().now()
            instante = self.corte.nanoseconds / 1e9
            self.ajustes_sensor = ajustes
            self.sensores = Sensores(semilla, instante)
            self.sensores.guardar_pose(instante, self.estado_pose())
            self.siguiente_captura = instante
            self.ultima_estimada = None
            self.seguia = False
            self.cambio_seguimiento = self.corte.nanoseconds
            self.ultima_captura = None
            self.ultima_entrega = None
            self.ultimo_sello_entregado = None
            self.capturas = self.entregas = 0
            self.marcas.clear()
            self.auditor = AuditorMarcas()
            self.pose_anterior = self.pov_anterior = None
            self.aviso_reinicio.publish(self.corte.to_msg())
        self.reinicio, self.tracking, self.camara = reinicio, tracking, camara
        self.config_sensor = config

    def recibir_marcha(self, mensaje):
        avance, lateral = mensaje.twist.linear.x, mensaje.twist.linear.y
        if isfinite(avance) and isfinite(lateral):
            sello = Time.from_msg(mensaje.header.stamp, clock_type=self.get_clock().clock_type)
            self.mando = (sello, max(-1.0, min(1.0, avance)), max(-1.0, min(1.0, lateral)))

    def estado_base(self):
        pose = self._pose_params
        terreno = float(altura_terreno(self.posicion, self.cajas)) if self.superficies_elevadas else ALTURA_SUELO
        return (*self.posicion, pose['altura_m'] + terreno - ALTURA_SUELO,
                pose['inclinacion_deg'], self.rumbo_inicial + pose['giro_deg'])

    def estado_pose(self):
        x, y, altura, inclinacion, rumbo = self.estado_base()
        lateral, vertical, pitch, yaw, roll = self.oscilacion.desplazamiento(self._cabeza_params)
        angulo = radians(rumbo)
        return (x - lateral * sin(angulo), y + lateral * cos(angulo), altura + vertical,
                inclinacion + pitch, rumbo + yaw, roll)

    def publicar(self):
        self.sincronizar_escena()
        ahora = self.get_clock().now()
        instante = ahora.nanoseconds / 1e9
        cola = self.sensores.cola
        if not self.seguimiento(instante):
            if self.seguia:
                self.cambio_seguimiento = ahora.nanoseconds
                self.corte = ahora
                self.marcas.clear()
                self.ultima_estimada = None
                self.aviso_reinicio.publish(ahora.to_msg())
            self.seguia = False
            cola.clear()
            return
        if not self.seguia:
            self.cambio_seguimiento = ahora.nanoseconds
        self.seguia = True
        if instante >= self.siguiente_captura:
            ideal = self.camara == 'ideal'
            periodo = 0.1 if ideal else 1 / self.ajustes_sensor['frecuencia_hz']
            self.siguiente_captura = max(self.siguiente_captura + periodo, instante + 0.001)
            estado = self.estado_pose()
            self.sensores.guardar_pose(instante, estado)
            pose = estado if ideal else self.sensores.estimar(instante, self.ajustes_sensor)
            if estado != self.pose_anterior:
                self.captura = self.capturar(estado)
                self.pose_anterior = estado
            latencia = 0.0 if ideal else self.ajustes_sensor['latencia_ms'] / 1000
            cola.append((instante + latencia, ahora.to_msg(), pose, self.captura))
            self.ultima_captura = ahora.nanoseconds
            self.capturas += 1
        while cola and cola[0][0] <= instante:
            _, sello, pose, captura = cola.popleft()
            self.entregar(sello, pose, captura)
            self.ultima_entrega = self.get_clock().now().nanoseconds
            self.ultimo_sello_entregado = sello_ns(sello)
            self.entregas += 1

    def seguimiento(self, instante):
        return self.tracking and (self.camara == 'ideal' or
                                  self.sensores.seguimiento(instante, self.ajustes_sensor))

    def publicar_pose(self):
        self.sincronizar_escena()
        ahora = self.get_clock().now()
        transcurrido = max(0.0, min(0.10, (ahora - self.paso_anterior).nanoseconds / 1e9))
        self.paso_anterior = ahora
        anterior = self.posicion
        if self.mando is not None:
            sello, avance, lateral = self.mando
            if (avance or lateral) and 0 <= (ahora - sello).nanoseconds < MANDO_VIGENTE_NS:
                giro = (self._pose_params['rumbo_marcha_deg']
                        if self._marcha_independiente else self._pose_params['giro_deg'])
                paso = paso_desde_mirada(avance, lateral, radians(self.rumbo_inicial + giro),
                                         transcurrido)
                self.posicion = avanzar(self.posicion, paso, self.cajas[0], self.obstaculos)
        recorrido = hypot(self.posicion[0] - anterior[0], self.posicion[1] - anterior[1])
        self.oscilacion.avanzar(recorrido, transcurrido, self._cabeza_params['temblor_hz'])
        estado = self.estado_pose()
        real = pose_gafas(*estado, marco=LINK_REAL)
        real.header.frame_id = MUNDO_REAL
        real.header.stamp = ahora.to_msg()
        self.tf.sendTransform(real)
        instante = ahora.nanoseconds / 1e9
        self.sensores.guardar_pose(instante, estado)
        if self.seguimiento(instante):
            estimada = (estado if self.camara == 'ideal'
                        else self.sensores.estimar(instante, self.ajustes_sensor))
            self.ultima_estimada = pose_gafas(*estimada).transform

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

    def capturar(self, estado):
        pose = pose_gafas(*estado)
        imagen, validos, distancias, _, clases, rgb = self.renderizar(
            pose, CAMARA, self.rayos_link, self.pixeles_camara)
        puntos = self.rayos[validos] * distancias[:, None]
        r, g, b = rgb.astype(np.uint32).T
        return puntos, np.flatnonzero(validos), (r << 16) | (g << 8) | b, clases, imagen

    def entregar(self, sello, pose, captura):
        puntos, pixeles, rgb, clases, imagen = captura
        cabecera = Header(stamp=sello, frame_id=OPTICAL)
        ideal = self.camara == 'ideal'
        if ideal:
            conservar = slice(None)
        else:
            puntos, conservar = self.sensores.degradar(puntos, self.ajustes_sensor)
        datos = np.empty(len(puntos), dtype=IDEAL_DTYPE if ideal else CLOUD_DTYPE)
        datos['x'], datos['y'], datos['z'] = puntos.T
        datos['rgb'], datos['pixel'] = rgb[conservar], pixeles[conservar]
        if ideal:
            datos['label'] = clases
        estimada = pose_gafas(*pose)
        estimada.header.stamp = sello
        self.pose_captura.publish(pose_optica(estimada))
        self.tf.sendTransform(estimada)
        if ideal:
            self.ideal.publish(create_cloud(cabecera, IDEAL_FIELDS, datos))
        else:
            self.nube.publish(create_cloud(cabecera, CLOUD_FIELDS, datos))
        if self.etiquetas.get_subscription_count():
            etiquetas = np.zeros(CAMARA.alto * CAMARA.ancho, dtype=np.uint8)
            etiquetas[pixeles] = clases
            self.etiquetas.publish(Image(
                header=Header(stamp=sello, frame_id=OPTICAL_REAL), encoding='mono8',
                width=CAMARA.ancho, height=CAMARA.alto, step=CAMARA.ancho, data=etiquetas.tobytes()))
        if self.info.get_subscription_count():
            fx, fy, cx, cy = CAMARA.fx, CAMARA.fy, CAMARA.cx, CAMARA.cy
            info = CameraInfo(
                header=cabecera, height=CAMARA.alto, width=CAMARA.ancho, distortion_model='plumb_bob',
                d=[0.0] * 5, k=[fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0],
                r=[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
                p=[fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0],
            )
            self.info.publish(info)
        if self.imagen.get_subscription_count():
            self.imagen.publish(imagen_rgb(CAMARA, imagen, cabecera))

    def recibir_marcas(self, mensaje):
        if not self.tracking:
            return
        marcas = {}
        ahora = self.get_clock().now()
        for marca in mensaje.markers:
            if marca.action != Marker.ADD or len(marca.points) != 2:
                continue
            sello = Time.from_msg(marca.header.stamp, clock_type=ahora.clock_type)
            if sello >= self.corte:
                restante = marca.lifetime.sec * 10**9 + marca.lifetime.nanosec
                extremos = np.array([(p.x, p.y, p.z - ELEVACION_RVIZ) for p in marca.points])
                color = 255 * np.array([marca.color.r, marca.color.g, marca.color.b])
                marcas[marca.id] = (ahora.nanoseconds + restante,
                                    (extremos, marca.color.a, marca.scale.x, color))
        self.marcas = marcas

    def marcas_activas(self, ahora):
        return {i: marca for i, (vence, marca) in self.marcas.items() if vence > ahora.nanoseconds}

    def publicar_metricas(self):
        self.sincronizar_escena()
        ahora = self.get_clock().now()
        real = pose_gafas(*self.estado_pose()).transform
        estimada = self.ultima_estimada
        activo = self.seguia
        posicion, angular = error_pose(real, estimada) if estimada is not None else (None, None)
        marcas = self.marcas_activas(ahora) if estimada is not None else {}
        auditoria = self.auditor.auditar(marcas, real, estimada, self.cajas, self.escenario)
        publicar_json(self.metricas, sello_ns=ahora.nanoseconds, camara=self.camara,
                      escenario=self.escenario, seguimiento=activo,
                      cambio_seguimiento_ns=self.cambio_seguimiento, pose_retenida=(
                          not activo and estimada is not None),
                      error_posicion_cm=posicion, error_orientacion_deg=angular,
                      capturas=self.capturas, entregas=self.entregas,
                      ultima_captura_ns=self.ultima_captura, ultima_entrega_ns=self.ultima_entrega,
                      ultimo_sello_entregado_ns=self.ultimo_sello_entregado,
                      **auditoria)

    def publicar_pov(self):
        self.sincronizar_escena()
        if not self.pov.get_subscription_count():
            return
        vista_p = self._vista_params
        fov = vista_p['fov_pov_deg']
        proyeccion = vista_p['fov_proyeccion_deg']
        opacidad = vista_p['opacidad_marcas_pct']
        if self.optica_pov != (fov, proyeccion):
            self.vista = VistaGafas(fov, proyeccion)
            self.optica_pov = (fov, proyeccion)
            self.pov_anterior = None
        estado = (self.escenario, *self.estado_pose())
        vista = self.vista
        if estado != self.pov_anterior:
            pose = pose_gafas(*estado[1:])
            fondo, validos, distancias, *_ = self.renderizar(
                pose, vista.plano, vista.rayos, vista.pixeles)
            self.fondo_pov = fondo
            self.profundidad_pov = np.full(len(fondo), np.inf)
            self.profundidad_pov[validos] = distancias
            self.pov_anterior = estado
        ahora = self.get_clock().now()
        pose = self.ultima_estimada
        marcas = self.marcas_activas(ahora).values() if pose is not None else ()
        origen = xyz(pose.translation) if pose is not None else np.zeros(3)
        rotacion = rotar(np.eye(3), pose.rotation) if pose is not None else np.eye(3)
        imagen = vista.componer(self.fondo_pov, origen, rotacion, marcas, opacidad / 100,
                                self._mostrar_marco,
                                self.profundidad_pov if self._ocultar_oclusiones else None)
        self.pov.publish(imagen_rgb(vista.plano, imagen, Header(
            stamp=ahora.to_msg(), frame_id=OPTICAL_REAL)))


def main():
    ejecutar(Escena)
