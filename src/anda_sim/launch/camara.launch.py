from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import EqualsSubstitution, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    radiales = {
        'geometria': ('radial', str),
        'separacion_m': ('0.64', float),
        'longitud_m': ('1.10', float),
        'radio_maximo_m': ('4.0', float),
        'max_lineas': ('6', int),
        'grosor_m': ('0.067', float),
        'frecuencia_geometria_hz': ('15.0', float),
        'suavizado_giro_s': ('0.18', float),
        'suavizado_posicion_s': ('0.2', float),
        'recentrado_m': ('2.0', float),
    }
    return LaunchDescription([
        DeclareLaunchArgument('visor', default_value='true'),
        DeclareLaunchArgument('clahe', default_value='false',
                              description='Realza el contraste del seguimiento visual.'),
        DeclareLaunchArgument('altura_m', default_value='1.2'),
        DeclareLaunchArgument('inclinacion_deg', default_value='30.0'),
        DeclareLaunchArgument('fov_horizontal_deg', default_value='65.0'),
        *(DeclareLaunchArgument(nombre, default_value=valor)
          for nombre, (valor, _) in radiales.items()),
        DeclareLaunchArgument('referencia_automatica', default_value=EqualsSubstitution(
            LaunchConfiguration('geometria'), 'corredor')),
        Node(package='anda_sim', executable='camara', output='screen', parameters=[{
            'visor': ParameterValue(LaunchConfiguration('visor'), value_type=bool),
            'clahe': ParameterValue(LaunchConfiguration('clahe'), value_type=bool),
            'referencia_automatica': ParameterValue(
                LaunchConfiguration('referencia_automatica'), value_type=bool),
            'altura_m': ParameterValue(LaunchConfiguration('altura_m'), value_type=float),
            'inclinacion_deg': ParameterValue(
                LaunchConfiguration('inclinacion_deg'), value_type=float),
            'fov_horizontal_deg': ParameterValue(
                LaunchConfiguration('fov_horizontal_deg'), value_type=float),
            **{nombre: ParameterValue(LaunchConfiguration(nombre), value_type=tipo)
               for nombre, (_, tipo) in radiales.items()},
        }]),
    ])
