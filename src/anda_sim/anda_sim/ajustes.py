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
MODOS = ('anclado', 'dinamico')


def declarar(nodo, ajustes):
    for nombre, ajuste in ajustes.items():
        nodo.declare_parameter(nombre, ajuste.defecto, ParameterDescriptor(
            description=ajuste.etiqueta,
            floating_point_range=[FloatingPointRange(
                from_value=ajuste.minimo, to_value=ajuste.maximo)],
        ))
