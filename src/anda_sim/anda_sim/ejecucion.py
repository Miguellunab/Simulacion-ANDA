"""Deja terminar el callback en curso antes de cerrar el contexto ROS."""

import signal

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions


def ejecutar(crear_nodo):
    terminar = False

    def solicitar_cierre(_senal, _marco):
        nonlocal terminar
        terminar = True

    for senal in (signal.SIGINT, signal.SIGTERM):
        signal.signal(senal, solicitar_cierre)

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    nodo = crear_nodo()
    ejecutor = SingleThreadedExecutor()
    ejecutor.add_node(nodo)
    try:
        while rclpy.ok() and not terminar:
            ejecutor.spin_once(timeout_sec=0.10)
    finally:
        ejecutor.shutdown()
        nodo.destroy_node()
        rclpy.try_shutdown()
