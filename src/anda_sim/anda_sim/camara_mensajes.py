"""Interfaz ROS de la cámara real."""

from rclpy.qos import QoSProfile, ReliabilityPolicy


ENTRADA_RGB = '/anda/camara/image_raw'
IMAGEN_RECIENTE = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
