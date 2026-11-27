import fcntl
import os
from pathlib import Path
from tempfile import gettempdir

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from anda_sim.ajustes import CAMARAS, MODOS, PERCEPTORES
from anda_sim.mundos import CAJAS


def aislar_sesion(contexto, reservas):
    solicitado = LaunchConfiguration('dominio_ros').perform(contexto)
    if solicitado == 'auto':
        dominios = range(40, 60)
    else:
        if not solicitado.isdecimal() or int(solicitado) > 101:
            raise ValueError('dominio_ros debe ser auto o un entero entre 0 y 101.')
        dominios = (int(solicitado),)

    raiz = Path(os.environ.get('XDG_RUNTIME_DIR') or gettempdir()) / f'anda-sim-{os.getuid()}'
    raiz.mkdir(mode=0o700, exist_ok=True)
    for dominio in dominios:
        reserva = (raiz / f'dominio-{dominio}.lock').open('a')
        try:
            fcntl.flock(reserva, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            reserva.close()
            continue
        # La descripción del launch retiene el archivo hasta el cierre del proceso.
        reservas.append(reserva)
        return [
            SetEnvironmentVariable('ROS_DOMAIN_ID', str(dominio)),
            LogInfo(msg=f'ANDA usa ROS_DOMAIN_ID={dominio}.'),
        ]
    raise RuntimeError('El dominio solicitado ya lo usa otra sesión de ANDA.')


def generate_launch_description():
    paquete = Path(get_package_share_directory('anda_sim'))
    config = paquete / 'config' / 'suelo.rviz'
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('qt', default_value=LaunchConfiguration('rviz')),
        DeclareLaunchArgument('escenario', default_value='interior',
                              choices=list(CAJAS)),
        DeclareLaunchArgument('modo', default_value=MODOS[0], choices=list(MODOS)),
        DeclareLaunchArgument('camara', default_value=CAMARAS[0], choices=list(CAMARAS)),
        DeclareLaunchArgument('perceptor', default_value=PERCEPTORES[0],
                              choices=list(PERCEPTORES)),
        DeclareLaunchArgument('dominio_ros', default_value='auto'),
        OpaqueFunction(function=aislar_sesion, args=[[]]),
        LogInfo(msg=[
            'ANDA usando paquete=', str(paquete),
            ' perceptor=', LaunchConfiguration('perceptor'),
            ' modo=', LaunchConfiguration('modo'),
        ]),
        Node(package='anda_sim', executable='escena', output='screen',
             parameters=[{'escenario': LaunchConfiguration('escenario'),
                          'camara': LaunchConfiguration('camara')}]),
        Node(package='anda_sim', executable='lineas', output='screen',
             parameters=[{'modo': LaunchConfiguration('modo'),
                          'perceptor': LaunchConfiguration('perceptor')}]),
        Node(package='anda_sim', executable='evaluacion', output='screen'),
        Node(package='anda_sim', executable='controles', output='screen',
             parameters=[{'escenario': LaunchConfiguration('escenario'),
                          'modo': LaunchConfiguration('modo'),
                          'camara': LaunchConfiguration('camara'),
                          'perceptor': LaunchConfiguration('perceptor')}],
             condition=IfCondition(LaunchConfiguration('qt'))),
        Node(package='rviz2', executable='rviz2', arguments=['-d', str(config)],
             condition=IfCondition(LaunchConfiguration('rviz')), output='screen'),
    ])
