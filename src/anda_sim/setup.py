from setuptools import find_packages, setup


setup(
    name='anda_sim',
    version='0.1.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/anda_sim']),
        ('share/anda_sim', ['package.xml']),
        ('share/anda_sim/launch', ['launch/suelo.launch.py']),
        ('share/anda_sim/config', ['config/suelo.rviz']),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    maintainer='Miguel',
    maintainer_email='Miguel@todo.todo',
    description='Simulación de líneas ancladas al suelo para ANDA.',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'controles = anda_sim.controles:main',
        'escena = anda_sim.escena:main',
        'lineas = anda_sim.lineas:main',
        'viture_udp = anda_sim.viture_udp:main',
    ]},
)
