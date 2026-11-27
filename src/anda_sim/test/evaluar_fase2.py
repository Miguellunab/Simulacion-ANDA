"""Ejecuta una matriz reproducible contra suelo.launch.py con Qt desactivado."""

import argparse
from collections import Counter
import json
from time import monotonic, monotonic_ns

from builtin_interfaces.msg import Time
from geometry_msgs.msg import TwistStamped
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from anda_sim.ajustes import PERCEPTORES, POSE, SENSORES
from anda_sim.evaluacion import dividir
from anda_sim.geometria import (
    METRICAS_LINEAS, METRICAS_SENSOR, METRICAS_SUELO, REINICIO_SEGUIMIENTO,
)
from anda_sim.movimiento import MANDO_MARCHA
from anda_sim.telemetria import sello_ns


CASOS = {
    'ideal_casa': {'camara': 'ideal'},
    'percepcion_casa': {},
    'percepcion_parque': {'escenario': 'exterior'},
    'escalon_65mm': {'escenario': 'estres'},
    'escalon_ruido': {'escenario': 'estres', 'ruido_cm': 6.0, 'perdida_pct': 60.0},
    'cesped_camuflado': {'escenario': 'exterior', 'camuflaje_pct': 100.0, 'giro_deg': -36.0},
    'marcha_anclado': {},
    'marcha_dinamico': {},
    'pose_con_deriva': {'frecuencia_hz': 8.0, 'latencia_ms': 70.0, 'error_pitch_deg': 3.0,
                       'error_yaw_deg': 5.0, 'error_roll_deg': 3.0,
                       'deriva_cm_s': 12.0, 'desfase_ms': 180.0},
    'sensor_combinado': {'ruido_cm': 2.0, 'perdida_pct': 35.0, 'frecuencia_hz': 6.0,
                         'latencia_ms': 120.0, 'error_pitch_deg': 3.0, 'error_yaw_deg': 5.0,
                         'error_roll_deg': 3.0, 'deriva_cm_s': 12.0, 'desfase_ms': 180.0},
    'sensor_combinado_dinamico': {
        'ruido_cm': 2.0, 'perdida_pct': 35.0, 'frecuencia_hz': 6.0, 'latencia_ms': 120.0,
        'error_pitch_deg': 3.0, 'error_yaw_deg': 5.0, 'error_roll_deg': 3.0,
        'deriva_cm_s': 12.0, 'desfase_ms': 180.0},
    'latencia_excesiva': {'latencia_ms': 450.0},
    'seguimiento_intermitente': {'periodo_fallo_s': 2.0, 'duracion_fallo_s': 1.1},
    'sin_profundidad': {'perdida_pct': 100.0},
    'sin_suelo_visible': {'inclinacion_deg': 0.0, 'giro_deg': 180.0},
}
CASOS_COMUNES = tuple(CASOS)
CASOS.update({
    'laboratorio': {'escenario': 'laboratorio'},
    'laboratorio_marcha': {'escenario': 'laboratorio'},
    'laboratorio_mirada_lateral': {'escenario': 'laboratorio', 'marcha_independiente': True,
                                  'giro_deg': 28.0},
    'laboratorio_patas': {'escenario': 'laboratorio', 'giro_deg': 32.0},
    'laboratorio_ruido': {'escenario': 'laboratorio', 'ruido_cm': 2.0, 'perdida_pct': 35.0},
    'laboratorio_ideal': {'escenario': 'laboratorio', 'camara': 'ideal'},
    'parque_con_cesped': {'escenario': 'exterior'},
    'camuflaje_con_cesped_exigido': CASOS['cesped_camuflado'],
})


class Ensayo(Node):
    def __init__(self):
        super().__init__('anda_ensayo_fase2')
        self.escena = AsyncParameterClient(self, '/anda_escena')
        self.lineas = AsyncParameterClient(self, '/anda_lineas')
        self.marcha = self.create_publisher(TwistStamped, MANDO_MARCHA, 1)
        self.corte = 0
        persistente = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Time, REINICIO_SEGUIMIENTO, self.reinicio, persistente)
        self.datos = {tema: [] for tema in (METRICAS_SENSOR, METRICAS_LINEAS, METRICAS_SUELO)}
        for tema, muestras in self.datos.items():
            self.create_subscription(String, tema,
                                     lambda msg, muestras=muestras: muestras.append(
                                         json.loads(msg.data)), 10)

    def reinicio(self, sello):
        self.corte = sello_ns(sello)

    def aplicar(self, cliente, parametros):
        futuro = cliente.set_parameters_atomically(
            [Parameter(nombre, value=valor) for nombre, valor in parametros.items()])
        rclpy.spin_until_future_complete(self, futuro, timeout_sec=5)
        if not futuro.done():
            raise RuntimeError(f'No hubo respuesta al cambiar {cliente.remote_node_name}.')
        respuesta = futuro.result().result
        if not respuesta.successful:
            raise RuntimeError(f'{cliente.remote_node_name} rechazó el ajuste: {respuesta.reason}')

    def ensayo(self, nombre, cambios, numero, segundos, perceptor='codex', memoria_6dof=True):
        escena = {clave: ajuste.defecto for clave, ajuste in (SENSORES | POSE).items()}
        escena.update(escenario='interior', camara='percepcion', reinicio=numero, semilla=42)
        if 'rumbo_marcha_deg' in POSE:
            escena['marcha_independiente'] = False
        escena.update(cambios)
        lineas = {'modo': 'dinamico' if nombre.endswith('_dinamico') else 'anclado'}
        if 'rumbo_marcha_deg' in POSE:
            lineas['exigir_cesped'] = nombre in ('camuflaje_con_cesped_exigido', 'parque_con_cesped')
        if perceptor in PERCEPTORES:
            lineas['perceptor'] = perceptor
            lineas['memoria_6dof'] = memoria_6dof
        self.aplicar(self.lineas, lineas)
        inicio_ros = self.get_clock().now().nanoseconds
        for muestras in self.datos.values():
            muestras.clear()
        self.aplicar(self.escena, escena)
        plazo = monotonic() + 5
        while self.corte < inicio_ros and monotonic() < plazo:
            rclpy.spin_once(self, timeout_sec=0.02)
        if self.corte < inicio_ros:
            raise RuntimeError('No se recibió el reinicio que delimita el ensayo.')
        corte_ensayo = self.corte
        inicio = monotonic()
        siguiente_mando = inicio
        marcha_laboratorio = nombre in ('laboratorio_marcha', 'laboratorio_mirada_lateral')
        en_marcha = marcha_laboratorio or nombre.startswith(('sensor_combinado', 'marcha_', 'pose_'))
        while monotonic() - inicio < segundos:
            rclpy.spin_once(self, timeout_sec=0.02)
            ahora = monotonic()
            if ahora >= siguiente_mando and en_marcha:
                mensaje = TwistStamped()
                mensaje.header.stamp = self.get_clock().now().to_msg()
                if marcha_laboratorio and 0.8 <= ahora - inicio <= 4.4:
                    mensaje.twist.linear.x = 0.95
                if not marcha_laboratorio:
                    if 0.8 <= ahora - inicio <= 2.8:
                        mensaje.twist.linear.x = 0.75
                    if 2.8 < ahora - inicio <= 3.7:
                        mensaje.twist.linear.y = 0.7
                self.marcha.publish(mensaje)
                siguiente_mando = ahora + 0.05
        return resumir(self.datos, corte_ensayo)


def percentil(muestras, campo, q):
    serie = [m[campo] for m in muestras if m.get(campo) is not None]
    return round(float(np.percentile(serie, q)), 2) if serie else None


def interrupciones(sensor, lineas):
    resultado = []
    for antes, despues in zip(sensor, sensor[1:]):
        campo = 'seguimiento'
        if antes[campo] != despues[campo]:
            cambio = despues.get('cambio_seguimiento_ns', despues['sello_ns'])
            if despues[campo]:
                posteriores = [m for m in lineas if m['sello_ns'] >= cambio and m['marcas']]
                medida = 'recuperacion_ms'
            else:
                if not antes['marcas']:
                    continue
                posteriores = [m for m in lineas if m['sello_ns'] >= cambio and not m['marcas']]
                medida = 'retirada_ms'
            if posteriores:
                resultado.append({medida: round((posteriores[0]['sello_ns'] - cambio) / 1e6)})
    return resultado


def resumir(datos, inicio):
    sensor = [m for m in datos[METRICAS_SENSOR] if m['sello_ns'] >= inicio]
    lineas = [m for m in datos[METRICAS_LINEAS]
              if m['sello_ns'] >= inicio and m.get('captura_ns', inicio) >= inicio]
    if not sensor or not lineas:
        raise RuntimeError('El launch no entregó las métricas esperadas en el dominio ROS.')
    ultimo_sello = sensor[-1].get('ultimo_sello_entregado_ns') or 0
    suelo = [m for m in datos[METRICAS_SUELO] if inicio <= m['captura_ns'] <= ultimo_sello]
    acumulado = Counter()
    for muestra in suelo:
        acumulado.update({k: muestra[k] for k in ('vp', 'fp', 'fn', 'observados', 'referencia',
                                                  'suelo_referencia')})
    vp, fp, fn = (acumulado[k] for k in ('vp', 'fp', 'fn'))
    huella = sum(m['muestras'] for m in sensor)
    peligrosas = sum(m['muestras_no_transitables'] for m in sensor)
    tras_entrada = [m for m in sensor if m['sello_ns'] >= inicio + 750_000_000]
    return {
        'capturas_entregadas': sensor[-1]['entregas'],
        'capturas_puntuadas': len(suelo),
        'precision': dividir(vp, vp + fp),
        'iou': dividir(vp, vp + fp + fn),
        'recall_total': dividir(vp, acumulado['suelo_referencia']),
        'cobertura': dividir(acumulado['observados'], acumulado['referencia']),
        'fp_cesped': sum(m['fp_por_clase'].get('2', 0) for m in suelo),
        'latencia_p95_ms': percentil(lineas, 'latencia_ms', 95),
        'proceso_p95_ms': percentil(lineas, 'procesamiento_ms', 95),
        'error_posicion_p95_cm': percentil(sensor, 'error_posicion_cm', 95),
        'error_angular_p95_deg': percentil(sensor, 'error_orientacion_deg', 95),
        'registro_p95_cm': percentil(sensor, 'error_registro_cm', 95),
        'salto_p95_cm': percentil(sensor, 'salto_cm', 95),
        'error_altura_p95_cm': percentil(sensor, 'error_altura_cm', 95),
        'marcas_max': max(m['marcas'] for m in sensor),
        'fraccion_con_marcas': dividir(sum(m['marcas'] > 0 for m in tras_entrada), len(tras_entrada)),
        'muestras_en_desnivel': sum(m.get('muestras_en_desnivel', 0) for m in sensor),
        'max_tramos_suelo': max((m.get('tramos_suelo', 0) for m in lineas), default=0),
        'rumbo_por_fuente': dict(Counter(m['rumbo'] for m in lineas if 'rumbo' in m)),
        'pose_por_fuente': dict(Counter(m['fuente_pose'] for m in lineas if 'fuente_pose' in m)),
        'descartes_tf': max(m['descartes_tf'] for m in lineas) - min(m['descartes_tf'] for m in lineas),
        'huella_no_transitable': dividir(peligrosas, huella),
        'muestras_de_huella': huella,
        'estados': sorted({m['estado'] for m in lineas}),
        'interrupciones': interrupciones(sensor, lineas),
    }


def main():
    opciones = argparse.ArgumentParser(description=__doc__)
    opciones.add_argument('--segundos', type=float, default=5.0)
    opciones.add_argument('--casos', nargs='+', choices=list(CASOS), default=list(CASOS))
    opciones.add_argument('--comparables', action='store_true',
                          help='Ejecuta solo los casos disponibles en la etiqueta anda-fase-2.')
    opciones.add_argument('--perceptor', choices=('basico_v1', 'codex', 'fase2c', 'ambos', 'todos'),
                          default='basico_v1',
                          help='Perceptor a evaluar contra suelo.launch.py.')
    opciones.add_argument('--sin-memoria', action='store_true',
                          help='Desactiva la memoria espacial 6DoF al evaluar fase2c o basico_v1.')
    args = opciones.parse_args()
    rclpy.init()
    nodo = Ensayo()
    try:
        for cliente in (nodo.escena, nodo.lineas):
            if not cliente.wait_for_services(timeout_sec=8):
                raise RuntimeError('Inicia suelo.launch.py y exporta ROS_DOMAIN_ID.')
        grafo = Counter(nodo.get_node_names())
        if any(grafo[nombre] > 1 for nombre in ('anda_escena', 'anda_lineas', 'anda_evaluacion')):
            raise RuntimeError('Hay varias instancias de ANDA en el dominio ROS.')
        seleccion = [n for n in args.casos if not args.comparables or n in CASOS_COMUNES]
        if args.perceptor == 'ambos':
            motores = ('basico_v1', 'fase2c')
        elif args.perceptor == 'todos':
            motores = ('basico_v1', 'fase2c', 'codex')
        else:
            motores = (args.perceptor,)
        inicio = monotonic_ns()
        paso = 0
        for motor in motores:
            mem = False if (motor in ('basico_v1', 'fase2c') and args.sin_memoria) else True
            for nombre in seleccion:
                resultado = nodo.ensayo(nombre, CASOS[nombre], inicio + paso, args.segundos,
                                        perceptor=motor, memoria_6dof=mem)
                paso += 1
                clave = f'{motor}:{nombre}' if len(motores) > 1 else nombre
                print(json.dumps({clave: resultado}, ensure_ascii=False), flush=True)
    finally:
        nodo.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
