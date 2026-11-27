"""Ajustes compartidos por los nodos y el panel."""

from typing import NamedTuple

from rcl_interfaces.msg import FloatingPointRange, ParameterDescriptor

from .movimiento import ALTURA_MAXIMA_GAFAS


class Ajuste(NamedTuple):
    etiqueta: str
    defecto: float
    minimo: float
    maximo: float
    unidad: str = ''
    escala: int = 1


POSE = {
    'altura_m': Ajuste('Altura de las gafas', 1.65, 0.75, ALTURA_MAXIMA_GAFAS, 'm', 100),
    'inclinacion_deg': Ajuste('Mirar hacia abajo', 32.0, 0.0, 75.0, '°'),
    'giro_deg': Ajuste('Girar la mirada', 0.0, -180.0, 180.0, '°'),
    'rumbo_marcha_deg': Ajuste('Rumbo de marcha', 0.0, -180.0, 180.0, '°'),
}
ANCLAJE = {
    'zona_muerta_deg': Ajuste('Zona muerta', 10.0, 0.0, 19.0, '°'),
    'espera_giro_ms': Ajuste('Confirmación del giro', 400.0, 0.0, 1500.0, 'ms'),
    'entrada_ms': Ajuste('Aparición', 300.0, 0.0, 1500.0, 'ms'),
    'salida_ms': Ajuste('Desvanecimiento', 380.0, 0.0, 1500.0, 'ms'),
}
CABEZA = {
    'oscilacion_vertical_cm': Ajuste('Oscilación vertical', 1.8, 0.0, 8.0, 'cm', 10),
    'oscilacion_lateral_cm': Ajuste('Oscilación lateral', 1.2, 0.0, 8.0, 'cm', 10),
    'oscilacion_angular_deg': Ajuste('Oscilación angular', 1.1, 0.0, 8.0, '°', 10),
    'temblor_deg': Ajuste('Intensidad del temblor', 0.1, 0.0, 3.0, '°', 10),
    'temblor_hz': Ajuste('Frecuencia del temblor', 8.0, 2.0, 9.0, 'Hz', 10),
}
VISTA = {
    'fov_pov_deg': Ajuste('FOV horizontal del entorno', 96.0, 75.0, 115.0, '°'),
    'fov_proyeccion_deg': Ajuste('FOV diagonal de proyección', 52.0, 30.0, 70.0, '°'),
    'opacidad_marcas_pct': Ajuste('Opacidad de las marcas', 92.0, 0.0, 100.0, '%'),
}
LINEAS = {
    'grosor_cm': Ajuste('Grosor', 6.7, 1.0, 22.0, 'cm', 10),
    'longitud_m': Ajuste('Longitud máxima', 3.2, 0.3, 3.2, 'm', 100),
    'separacion_m': Ajuste('Separación', 0.64, 0.32, 1.60, 'm', 100),
    'cantidad': Ajuste('Cantidad del corredor', 8.0, 1.0, 12.0),
    'caducidad_ms': Ajuste('Vigencia desde la captura', 350.0, 100.0, 1500.0, 'ms'),
}
PERCEPCION = {
    'tolerancia_cm': Ajuste('Tolerancia base al plano', 3.5, 1.0, 8.0, 'cm', 10),
    'pendiente_deg': Ajuste('Inclinación máxima del plano', 12.0, 2.0, 25.0, '°'),
    'altura_suelo_m': Ajuste('Altura de cámara esperada', 1.65, 0.75, 2.25, 'm', 100),
}
SENSORES = {
    'frecuencia_hz': Ajuste('Frecuencia RGB y profundidad', 10.0, 2.0, 30.0, 'Hz'),
    'ruido_cm': Ajuste('Ruido de profundidad σ', 0.0, 0.0, 20.0, 'cm', 10),
    'perdida_pct': Ajuste('Pérdida de puntos', 0.0, 0.0, 100.0, '%'),
    'latencia_ms': Ajuste('Latencia de entrega', 0.0, 0.0, 700.0, 'ms'),
    'error_pitch_deg': Ajuste('Sesgo de inclinación', 0.0, -20.0, 20.0, '°', 10),
    'error_yaw_deg': Ajuste('Sesgo de rumbo', 0.0, -25.0, 25.0, '°', 10),
    'error_roll_deg': Ajuste('Sesgo de alabeo', 0.0, -20.0, 20.0, '°', 10),
    'deriva_cm_s': Ajuste('Deriva de posición en X', 0.0, -25.0, 25.0, 'cm/s', 10),
    'desfase_ms': Ajuste('Desfase pose–cámara (pose anterior)', 0.0, 0.0, 500.0, 'ms'),
    'periodo_fallo_s': Ajuste('Tiempo activo entre fallos (0 desactiva)', 0.0, 0.0, 30.0, 's', 10),
    'duracion_fallo_s': Ajuste('Duración del fallo', 1.0, 0.1, 10.0, 's', 10),
    'camuflaje_pct': Ajuste('Camuflaje del césped', 0.0, 0.0, 100.0, '%'),
}
MODOS = ('anclado', 'dinamico')
CAMARAS = ('percepcion', 'ideal')
RUMBOS = ('auto', 'estimado', 'mirada')
PERCEPTORES = ('basico_v1', 'fase2c', 'codex')


def declarar(nodo, ajustes):
    for nombre, ajuste in ajustes.items():
        nodo.declare_parameter(nombre, ajuste.defecto, ParameterDescriptor(
            description=ajuste.etiqueta,
            floating_point_range=[FloatingPointRange(
                from_value=ajuste.minimo, to_value=ajuste.maximo)],
        ))


def leer(nodo, ajustes):
    return {p.name: p.value for p in nodo.get_parameters(list(ajustes))}
