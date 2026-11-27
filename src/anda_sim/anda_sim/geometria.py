"""Convenciones compartidas por la cámara y el nodo de líneas."""

import numpy as np
from sensor_msgs.msg import PointField


DESCONOCIDO = 0
SUELO = 1
CESPED = 2
PARED = 3
OBSTACULO = 4

ODOM = 'odom'
OPTICAL = 'glasses_optical'
MUNDO_REAL = 'anda_mundo_real'
OPTICAL_REAL = 'glasses_optical_real'
MARCAS = '/anda/lineas'
COLOR_MARCA = (234, 40, 49)
ELEVACION_RVIZ = 0.012
REINICIO_SEGUIMIENTO = '/anda/reinicio_seguimiento'
NUBE = '/anda/sensor/nube'
POSE_CAPTURA = '/anda/sensor/pose_captura'
NUBE_IDEAL = '/anda/sim/ideal/nube'
ETIQUETAS = '/anda/sim/referencia/etiquetas'
PREDICCION = '/anda/percepcion/prediccion'
METRICAS_SENSOR = '/anda/evaluacion/sensor'
METRICAS_LINEAS = '/anda/evaluacion/lineas'
METRICAS_SUELO = '/anda/evaluacion/suelo'
CLOUD_DTYPE = np.dtype([
    ('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('rgb', '<u4'), ('pixel', '<u4'),
])
IDEAL_DTYPE = np.dtype(CLOUD_DTYPE.descr + [('label', '<u4')])
PREDICCION_DTYPE = np.dtype([('pixel', '<u4'), ('label', '<u4')])


def campos_nube(dtype):
    return [PointField(name=nombre, offset=dtype.fields[nombre][1], count=1,
                       datatype=PointField.FLOAT32 if dtype[nombre].kind == 'f'
                       else PointField.UINT32)
            for nombre in dtype.names]


CLOUD_FIELDS = campos_nube(CLOUD_DTYPE)
IDEAL_FIELDS = campos_nube(IDEAL_DTYPE)
PREDICCION_FIELDS = campos_nube(PREDICCION_DTYPE)


def rotar(puntos, q):
    """Aplica el cuaternión unitario de ROS a uno o varios puntos."""
    eje = np.array([q.x, q.y, q.z])
    cruz = 2 * np.cross(eje, puntos)
    return puntos + q.w * cruz + np.cross(eje, cruz)


def xyz(vector):
    return np.array([vector.x, vector.y, vector.z])
