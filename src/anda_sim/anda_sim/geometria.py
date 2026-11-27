"""Convenciones compartidas por la cámara y el nodo de líneas."""

import numpy as np
from sensor_msgs.msg import PointField


SUELO = 1
CESPED = 2
PARED = 3
OBSTACULO = 4

ODOM = 'odom'
OPTICAL = 'glasses_optical'
RUMBO = 'anda_rumbo'
MARCAS = '/anda/lineas'
COLOR_MARCA = (234, 40, 49)
REINICIO_SEGUIMIENTO = '/anda/reinicio_seguimiento'
VIGENCIA_MARCAS_NS = 350_000_000
CLOUD_DTYPE = np.dtype([
    ('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('rgb', '<u4'), ('label', '<u4'),
])
CLOUD_FIELDS = [
    PointField(name=name, offset=4 * i, count=1,
               datatype=PointField.FLOAT32 if i < 3 else PointField.UINT32)
    for i, name in enumerate(CLOUD_DTYPE.names)
]


def rotar(puntos, q):
    """Aplica el cuaternión unitario de ROS a uno o varios puntos."""
    eje = np.array([q.x, q.y, q.z])
    cruz = 2 * np.cross(eje, puntos)
    return puntos + q.w * cruz + np.cross(eje, cruz)


def xyz(vector):
    return np.array([vector.x, vector.y, vector.z])
