"""Consume observaciones sincronizadas y publica las marcas del corredor."""

from collections import deque
from re import fullmatch
from time import perf_counter

from builtin_interfaces.msg import Time as Sello
from geometry_msgs.msg import Point, TransformStamped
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

from .ajustes import ANCLAJE, LINEAS, MODOS, PERCEPCION, PERCEPTORES, RUMBOS, declarar, leer
from .anclaje import Anclaje
from .basico_v1 import MotorBasicoV1
from .corredor import CELDA, FILAS, Estilo, trazar
from .ejecucion import ejecutar
from .geometria import (
    CLOUD_DTYPE, COLOR_MARCA, DESCONOCIDO, ELEVACION_RVIZ, IDEAL_DTYPE, MARCAS,
    METRICAS_LINEAS, NUBE, NUBE_IDEAL, ODOM, PREDICCION,
    POSE_CAPTURA, PREDICCION_DTYPE, PREDICCION_FIELDS, REINICIO_SEGUIMIENTO, SUELO, rotar, xyz,
)
from .memoria import MemoriaEspacial6DoF, trazar_sin_memoria_2c
from .percepcion import segmentar
from .percepcion_2c import segmentar_2c
from .rumbo import RumboEstimado
from .telemetria import publicar_json, sello_ns


ESPERA_TF_NS = 150_000_000


class Lineas(Node):
    def __init__(self):
        super().__init__('anda_lineas')
        self.declare_parameter('modo', MODOS[0])
        self.declare_parameter('perceptor', PERCEPTORES[0])
        self.declare_parameter('memoria_6dof', True)
        self.declare_parameter('color', '#%02x%02x%02x' % COLOR_MARCA)
        self.declare_parameter('filtro_verde', True)
        self.declare_parameter('exigir_cesped', False)
        self.declare_parameter('fuente_rumbo', RUMBOS[0])
        for ajustes in (ANCLAJE, LINEAS, PERCEPCION):
            declarar(self, ajustes)
        self.add_on_set_parameters_callback(self.validar)
        if hasattr(self, 'add_post_set_parameters_callback'):
            self.add_post_set_parameters_callback(lambda _: setattr(self, '_params_sucios', True))
        self.tf = Buffer(node=self)
        self.listener = TransformListener(self.tf, self)
        self.nubes_pendientes = deque(maxlen=16)
        self.poses_captura = {}
        self.marcos_directos = set()
        self.corte = self.procesada = None
        self.ids_publicados = set()
        self.ultima_publicacion = None
        self.anclaje = None
        self.memoria_espacial = MemoriaEspacial6DoF()
        self.motor_v1 = MotorBasicoV1()
        self.id_base = 0
        self.camara = None
        self.estado = 'esperando'
        self.ultimo_estado = None
        self.caducadas = self.sin_tf = 0
        self.config = None
        self._params_sucios = True
        self.anclaje_ajuste = {}
        self.sincronizar()
        self.create_subscription(TransformStamped, POSE_CAPTURA, self.recibir_pose, 16)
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
                     and (p.name != 'perceptor' or p.value in PERCEPTORES)
                     and (p.name != 'fuente_rumbo' or p.value in RUMBOS)
                     and (p.name != 'color' or fullmatch(r'#[0-9a-fA-F]{6}', p.value))
                     for p in parametros)
        if valido and not hasattr(self, 'add_post_set_parameters_callback'):
            self._params_sucios = True
        return SetParametersResult(successful=valido,
                                   reason='' if valido else 'Modo, perceptor, fuente o color inválido.')

    def sincronizar(self):
        if not self._params_sucios:
            return
        self._params_sucios = False
        linea = leer(self, LINEAS)
        estilo = Estilo(linea['grosor_cm'] / 100, linea['longitud_m'], linea['separacion_m'],
                        int(linea['cantidad']))
        modo, perceptor, memoria_6dof, color, filtro, rumbo, exigir_cesped = (
            p.value for p in self.get_parameters([
                'modo', 'perceptor', 'memoria_6dof', 'color', 'filtro_verde',
                'fuente_rumbo', 'exigir_cesped',
            ])
        )
        self.fuente_rumbo, self.exigir_cesped = rumbo, exigir_cesped
        self.modo, self.perceptor, self.memoria_6dof = modo, perceptor, bool(memoria_6dof)
        self.estilo, self.filtro = estilo, filtro
        self.motor_v1.set_estilo(estilo)
        self.color = tuple(int(color[i:i + 2], 16) / 255 for i in (1, 3, 5))
        self.vigencia_ns = int(linea['caducidad_ms'] * 1e6)
        self.percepcion = leer(self, PERCEPCION)
        self.anclaje_ajuste = leer(self, ANCLAJE)
        config = (modo, perceptor, self.memoria_6dof, estilo, filtro, rumbo, exigir_cesped,
                  self.percepcion)
        if config != self.config:
            self.config = config
            self.invalidar('esperando')

    def invalidar(self, estado):
        siguiente = self.id_base + FILAS + 1
        if self.anclaje is not None:
            siguiente = max(siguiente, self.anclaje.siguiente_id)
        if hasattr(self, 'motor_v1'):
            siguiente = max(siguiente, self.motor_v1.anclaje.siguiente_id)
        self.id_base = siguiente
        self.anclaje = Anclaje(self.estilo)
        self.anclaje.siguiente_id = self.id_base
        self.memoria_espacial.reset()
        self.motor_v1.reset(self.id_base)
        self.extremos_dinamicos = []
        self.sello = None
        self.superficie = None
        self.rumbo_estimado = RumboEstimado()
        self.estado = estado

    def reiniciar(self, mensaje):
        corte = Time.from_msg(mensaje, clock_type=self.get_clock().clock_type)
        if self.corte is not None and corte <= self.corte:
            return
        self.corte = corte
        self.poses_captura = {clave: pose for clave, pose in self.poses_captura.items()
                              if clave[0] >= corte.nanoseconds}
        self.nubes_pendientes = deque(
            (pendiente for pendiente in self.nubes_pendientes if pendiente[0] >= corte), maxlen=16)
        if self.procesada is None or self.procesada < corte:
            self.invalidar('reinicio')
            self.publicar(corte)

    def recibir_pose(self, pose):
        stamp = sello_ns(pose.header.stamp)
        if pose.header.frame_id != ODOM or (self.corte is not None and stamp < self.corte.nanoseconds):
            return
        self.marcos_directos.add(pose.child_frame_id)
        self.poses_captura[stamp, pose.child_frame_id] = pose.transform
        if len(self.poses_captura) > 48:
            self.poses_captura.pop(next(iter(self.poses_captura)))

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
            marco = nube.header.frame_id
            tf = self.poses_captura.get((sello.nanoseconds, marco))
            fuente = 'captura'
            try:
                if tf is None:
                    if marco in self.marcos_directos and self.count_publishers(POSE_CAPTURA):
                        raise TransformException('Esperando la pose de esta captura')
                    tf = self.tf.lookup_transform(ODOM, marco, sello).transform
                    fuente = 'tf'
            except TransformException:
                if (ahora - recibida).nanoseconds < ESPERA_TF_NS:
                    pendientes.append(pendiente)
                else:
                    self.sin_tf += 1
                    descarte = 'sin_tf'
            else:
                self.procesada = sello
                self.fuente_pose = fuente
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
                           procesamiento_ms=(perf_counter() - inicio) * 1000,
                           fuente_pose=self.fuente_pose)

        ahora = self.get_clock().now()
        if captura is not None:
            detalle['latencia_ms'] = (ahora - sello).nanoseconds / 1e6
        cantidad = self.publicar(ahora)
        estado = (self.estado, cantidad, self.caducadas, self.sin_tf)
        if detalle or estado != self.ultimo_estado:
            publicar_json(self.metricas, sello_ns=ahora.nanoseconds, estado=self.estado,
                          modo=self.modo, perceptor=self.perceptor, memoria_6dof=self.memoria_6dof,
                          camara=self.camara, marcas=cantidad,
                          descartes_caducidad=self.caducadas, descartes_tf=self.sin_tf, **detalle)
        self.ultimo_estado = estado

    def evaluar(self, nube, sello, tf, ideal):
        disponibles = {campo.name for campo in nube.fields}
        requeridos = {'x', 'y', 'z'}
        if ideal:
            requeridos.add('label')
        elif self.filtro or self.exigir_cesped:
            requeridos.add('rgb')
        if not requeridos <= disponibles:
            self.invalidar('campos_incompletos')
            return {}
        campos = requeridos | ({'rgb', 'pixel'} & disponibles)
        datos = None
        if not nube.is_bigendian and nube.height == 1:
            nombres = [f.name for f in nube.fields]
            if not ideal and nube.point_step == CLOUD_DTYPE.itemsize and nombres == list(CLOUD_DTYPE.names):
                datos = np.frombuffer(nube.data, dtype=CLOUD_DTYPE, count=nube.width)
            elif ideal and nube.point_step == IDEAL_DTYPE.itemsize and nombres == list(IDEAL_DTYPE.names):
                datos = np.frombuffer(nube.data, dtype=IDEAL_DTYPE, count=nube.width)
        if datos is None:
            datos = read_points(nube, field_names=list(campos)).ravel()
        puntos = np.column_stack((datos['x'], datos['y'], datos['z']))
        validos = np.isfinite(puntos).all(axis=1) & (puntos[:, 2] > 0)
        validos &= (abs(puntos) <= 12.0).all(axis=1)
        origen = xyz(tf.translation)
        rotacion = rotar(np.eye(3), tf.rotation)
        puntos_cam = puntos[validos]
        mundo = puntos_cam.astype(np.float64) @ rotacion + origen
        frente = rotacion[2]
        captura = sello.nanoseconds / 1e9

        if not ideal and self.perceptor == 'basico_v1':
            rgb = None
            if 'rgb' in campos and (self.filtro or self.exigir_cesped):
                empaquetado = datos['rgb'][validos].view(np.uint32)
                rgb = np.column_stack([(empaquetado >> bits) & 255 for bits in (16, 8, 0)])
            presentacion = self.get_clock().now().nanoseconds / 1e9
            clases, plano, detalle = self.motor_v1.procesar(
                mundo, rgb, origen, frente, captura,
                self.percepcion['tolerancia_cm'] / 100,
                self.percepcion['pendiente_deg'],
                self.percepcion['altura_suelo_m'],
                self.filtro, self.exigir_cesped, self.anclaje_ajuste,
                modo=self.modo, fuente_rumbo=self.fuente_rumbo,
                usar_memoria=self.memoria_6dof, presentacion_s=presentacion,
            )
            if 'pixel' in campos and self.prediccion.get_subscription_count() > 0:
                salida = np.empty(len(clases), dtype=PREDICCION_DTYPE)
                salida['pixel'], salida['label'] = datos['pixel'][validos], clases
                self.prediccion.publish(create_cloud(nube.header, PREDICCION_FIELDS, salida))
            valido = detalle.pop('valido', False)
            gracia = detalle.pop('gracia', False)
            self.superficie = plano
            if not valido:
                if gracia:
                    self.estado = 'evaluada'
                    self.sello = sello
                    return detalle
                self.invalidar('sin_puntos' if not len(clases) else 'sin_suelo')
                return detalle
            self.estado = 'evaluada'
            self.sello = sello
            return detalle

        plano = None
        diag = None
        if ideal:
            clases = datos['label'][validos]
        else:
            rgb = None
            if 'rgb' in campos and (self.filtro or self.exigir_cesped):
                empaquetado = datos['rgb'][validos].view(np.uint32)
                rgb = np.column_stack([(empaquetado >> bits) & 255 for bits in (16, 8, 0)])
            previa = self.superficie
            if self.sello is None or (sello - self.sello).nanoseconds > 400_000_000:
                previa = None
            if self.perceptor == 'fase2c':
                clases, plano, diag = segmentar_2c(
                    mundo, rgb, origen, self.percepcion['tolerancia_cm'] / 100,
                    self.percepcion['pendiente_deg'], self.filtro, previa,
                    self.percepcion['altura_suelo_m'], self.exigir_cesped,
                    puntos_cam=puntos_cam,
                )
            else:
                clases, plano = segmentar(
                    mundo, rgb, origen, self.percepcion['tolerancia_cm'] / 100,
                    self.percepcion['pendiente_deg'], self.filtro, previa,
                    self.percepcion['altura_suelo_m'], self.exigir_cesped,
                )
            self.superficie = plano
        if 'pixel' in campos and self.prediccion.get_subscription_count() > 0:
            salida = np.empty(len(clases), dtype=PREDICCION_DTYPE)
            salida['pixel'], salida['label'] = datos['pixel'][validos], clases
            self.prediccion.publish(create_cloud(nube.header, PREDICCION_FIELDS, salida))

        detalle = dict(puntos=len(clases), puntos_suelo=int(np.count_nonzero(clases == SUELO)),
                       puntos_desconocidos=int(np.count_nonzero(clases == DESCONOCIDO)),
                       tramos_suelo=len(plano.tramos) if plano is not None else 0)
        if not detalle['puntos_suelo']:
            self.invalidar('sin_puntos' if not len(clases) else 'sin_suelo')
            return detalle

        trazador = None
        if not ideal and self.perceptor == 'fase2c':
            horizonte = diag['horizonte_seguro']
            if self.memoria_6dof:
                self.memoria_espacial.actualizar(mundo, clases, origen, captura, plano, diag)
                trazador = self.memoria_espacial.trazador(horizonte)
                detalle['celdas_memoria'] = self.memoria_espacial.celdas_activas()
            else:
                def trazador(pts, cls, ori, fre, est=self.estilo, pl=plano,
                             ini=None, rut=None, _h=horizonte):
                    return trazar_sin_memoria_2c(pts, cls, ori, fre, est, pl, ini, rut,
                                                 horizonte=_h)
                detalle['celdas_memoria'] = 0
            detalle['horizonte_m'] = round(horizonte, 2)

        fuente = 'mirada'
        usa_estimado = self.fuente_rumbo == 'estimado' or (
            self.fuente_rumbo == 'auto' and self.modo == 'anclado')
        if usa_estimado:
            frente, fuente = self.rumbo_estimado.actualizar(
                origen, frente, captura, self.anclaje.ruta)
        detalle['rumbo'] = fuente
        if self.modo == 'anclado':
            presentacion = self.get_clock().now().nanoseconds / 1e9
            self.anclaje.actualizar(mundo, clases, origen, frente, captura, self.anclaje_ajuste,
                                    plano, presentacion, trazador=trazador)
        else:
            funcion = trazar if trazador is None else trazador
            extremos = funcion(mundo, clases, origen, frente, self.estilo, plano)
            self.extremos_dinamicos = []
            if extremos:
                direccion = frente[:2] / np.linalg.norm(frente[:2])
                for a, b in zip(extremos[::2], extremos[1::2]):
                    distancia = (np.asarray(a[:2]) - origen[:2]) @ direccion
                    fila = round((distancia + CELDA / 2) / self.estilo.separacion)
                    self.extremos_dinamicos.append((self.id_base + fila, (a, b)))
        self.estado = 'evaluada'
        self.sello = sello
        return detalle

    def publicar(self, ahora):
        restantes = self.vigencia_ns - (ahora - self.sello).nanoseconds if self.sello else 0
        marcas = ()
        if restantes > 0:
            if self.camara != 'ideal' and self.perceptor == 'basico_v1':
                marcas = self.motor_v1.visibles(ahora.nanoseconds / 1e9, self.modo)
            elif self.modo == 'dinamico':
                marcas = ((i, par, 1.0) for i, par in self.extremos_dinamicos)
            else:
                marcas = self.anclaje.visibles(ahora.nanoseconds / 1e9)
        marcas = tuple(marcas)
        firma = (self.sello, self.color, tuple((i, opacidad) for i, _, opacidad in marcas))
        if firma == self.ultima_publicacion:
            return len(self.ids_publicados)
        self.ultima_publicacion = firma
        marcadores = []
        activos = set()
        for id_marca, puntos, opacidad in marcas:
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
