"""Panel de pose para la persona simulada."""

import os
import signal
from time import monotonic_ns

from geometry_msgs.msg import TwistStamped
import rclpy
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from rclpy.signals import SignalHandlerOptions
from python_qt_binding.QtCore import QEvent, Qt, QTimer
from python_qt_binding.QtWidgets import (
    QApplication, QCheckBox, QComboBox, QFormLayout, QHBoxLayout, QLabel, QPushButton,
    QSlider, QTabWidget, QVBoxLayout, QWidget,
)

from .ajustes import ANCLAJE, CABEZA, MODOS, POSE, VISTA
from .movimiento import MANDO_MARCHA


TECLAS_MARCHA = {
    Qt.Key_W: (1, 0), Qt.Key_S: (-1, 0), Qt.Key_A: (0, 1), Qt.Key_D: (0, -1),
}


class Controles(QWidget):
    def __init__(self, nodo):
        super().__init__()
        self.nodo = nodo
        self.clientes = {equipo: AsyncParameterClient(nodo, '/anda_' + equipo)
                         for equipo in ('escena', 'lineas')}
        self.marcha = nodo.create_publisher(TwistStamped, MANDO_MARCHA, 1)
        self.enviados = {}
        self.pendientes = {}
        self.deslizadores = {}
        self.teclas_pulsadas = set()
        self.reinicio = 0

        self.setWindowTitle('ANDA · Movimiento')
        self.resize(425, 335)
        panel = QVBoxLayout(self)
        instrucciones = QLabel('Con este panel activo, usa WASD para caminar\nen la dirección de la mirada.')
        panel.addWidget(instrucciones)
        pestanas = QTabWidget()
        panel.addWidget(pestanas)
        formularios = {}
        for titulo, ajustes in (('Movimiento', POSE), ('Anclaje', ANCLAJE),
                                ('Cabeza', CABEZA), ('Vista', VISTA)):
            pagina = QWidget()
            formulario = QFormLayout(pagina)
            formularios[titulo] = formulario
            pestanas.addTab(pagina, titulo)
            for parametro, ajuste in ajustes.items():
                self.agregar(formulario, parametro, ajuste)

        self.escenario = QComboBox()
        self.escenario.addItem('Interior · Casa', 'interior')
        self.escenario.addItem('Exterior · Parque', 'exterior')
        self.escenario.setCurrentIndex(self.escenario.findData(nodo.get_parameter('escenario').value))
        formularios['Movimiento'].insertRow(0, 'Escenario', self.escenario)
        self.modo = QComboBox()
        self.modo.addItem('Anclaje adaptativo', 'anclado')
        self.modo.addItem('Dinámico original', 'dinamico')
        self.modo.setCurrentIndex(self.modo.findData(nodo.get_parameter('modo').value))
        formularios['Anclaje'].insertRow(0, 'Modo de líneas', self.modo)
        self.marco_pov = QCheckBox('Mostrar borde de proyección')
        self.marco_pov.setChecked(True)
        formularios['Vista'].addRow(self.marco_pov)

        marcha = QHBoxLayout()
        panel.addLayout(marcha)
        self.retroceder = QPushButton('Retroceder')
        self.avanzar = QPushButton('Caminar hacia delante')
        for boton in (self.retroceder, self.avanzar):
            boton.pressed.connect(self.publicar_marcha)
            boton.released.connect(self.publicar_marcha)
            marcha.addWidget(boton)

        self.tracking = QCheckBox('Seguimiento activo')
        self.tracking.setChecked(True)
        marcha = QHBoxLayout()
        panel.addLayout(marcha)
        marcha.addWidget(self.tracking)
        reiniciar = QPushButton('Volver al inicio')
        reiniciar.clicked.connect(self.reiniciar)
        marcha.addWidget(reiniciar)

        self.estado = QLabel('Conectando con la escena…')
        panel.addWidget(self.estado)
        self.temporizador = QTimer(self)
        self.temporizador.timeout.connect(self.actualizar)
        self.escenario.currentIndexChanged.connect(self.reiniciar)
        QApplication.instance().installEventFilter(self)
        self.temporizador.start(50)

    def eventFilter(self, objeto, evento):
        tipo = evento.type()
        if objeto is self and tipo in (QEvent.WindowDeactivate, QEvent.Hide):
            self.teclas_pulsadas.clear()
            self.avanzar.setDown(False)
            self.retroceder.setDown(False)
            self.publicar_marcha()
        if (tipo in (QEvent.KeyPress, QEvent.KeyRelease) and isinstance(objeto, QWidget)
                and objeto.window() is self and evento.key() in TECLAS_MARCHA):
            if (tipo == QEvent.KeyPress
                    and evento.modifiers() & (Qt.ControlModifier | Qt.AltModifier | Qt.MetaModifier)):
                return super().eventFilter(objeto, evento)
            if not evento.isAutoRepeat():
                tecla = evento.key()
                if tipo == QEvent.KeyPress:
                    self.teclas_pulsadas.add(tecla)
                else:
                    self.teclas_pulsadas.discard(tecla)
                self.publicar_marcha()
            return True
        return super().eventFilter(objeto, evento)

    def publicar_marcha(self):
        mensaje = TwistStamped()
        mensaje.header.stamp = self.nodo.get_clock().now().to_msg()
        if self.isActiveWindow():
            avance = sum(TECLAS_MARCHA[tecla][0] for tecla in self.teclas_pulsadas)
            lateral = sum(TECLAS_MARCHA[tecla][1] for tecla in self.teclas_pulsadas)
            avance += self.avanzar.isDown() - self.retroceder.isDown()
            mensaje.twist.linear.x = float(avance)
            mensaje.twist.linear.y = float(lateral)
        self.marcha.publish(mensaje)

    def agregar(self, formulario, parametro, ajuste):
        titulo, defecto, minimo, maximo, unidad, escala = ajuste
        control = QSlider(Qt.Horizontal)
        control.setRange(round(minimo * escala), round(maximo * escala))
        control.setValue(round(defecto * escala))
        control.setAccessibleName(titulo)
        valor = QLabel()
        valor.setMinimumWidth(62)

        def mostrar(numero):
            decimales = len(str(escala)) - 1
            valor.setText(f'{numero / escala:.{decimales}f} {unidad}')

        mostrar(control.value())
        control.valueChanged.connect(mostrar)
        fila = QHBoxLayout()
        fila.addWidget(control, 1)
        fila.addWidget(valor)
        formulario.addRow(titulo, fila)
        self.deslizadores[parametro] = control, escala

    def reiniciar(self):
        self.teclas_pulsadas.clear()
        self.reinicio = monotonic_ns()
        for parametro, ajuste in POSE.items():
            control, escala = self.deslizadores[parametro]
            control.setValue(round(ajuste.defecto * escala))
        self.tracking.setChecked(True)

    def actualizar(self):
        if not rclpy.ok():
            self.close()
            return
        rclpy.spin_once(self.nodo, timeout_sec=0)
        self.publicar_marcha()
        valores = {nombre: control.value() / escala
                   for nombre, (control, escala) in self.deslizadores.items()}
        lineas = {nombre: valores.pop(nombre) for nombre in ANCLAJE}
        lineas['modo'] = self.modo.currentData()
        valores['escenario'] = self.escenario.currentData()
        valores['tracking'] = self.tracking.isChecked()
        valores['reinicio'] = self.reinicio
        valores['mostrar_marco'] = self.marco_pov.isChecked()
        estados = [self.enviar('escena', valores), self.enviar('lineas', lineas)]
        self.estado.setText('Simulación conectada' if not any(estados) else ' · '.join(filter(None, estados)))

    def enviar(self, equipo, valores):
        cliente = self.clientes[equipo]
        if not cliente.services_are_ready():
            self.enviados.pop(equipo, None)
            self.pendientes.pop(equipo, None)
            return f'Esperando nodo de {equipo}…'
        pendiente = self.pendientes.get(equipo)
        if pendiente is not None:
            if not pendiente.done():
                return None
            del self.pendientes[equipo]
            respuesta = pendiente.result()
            if respuesta is None or not respuesta.result.successful:
                self.enviados.pop(equipo, None)
                return f'El nodo de {equipo} rechazó un ajuste'
        if valores != self.enviados.get(equipo):
            self.pendientes[equipo] = cliente.set_parameters_atomically([
                Parameter(nombre, value=valor) for nombre, valor in valores.items()
            ])
            self.enviados[equipo] = valores
        return None


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    nodo = rclpy.create_node('anda_controles')
    nodo.declare_parameter('escenario', 'interior')
    nodo.declare_parameter('modo', MODOS[0])
    if os.getenv('DISPLAY'):
        os.environ.setdefault('QT_QPA_PLATFORM', 'xcb')
    app = QApplication([])
    signal.signal(signal.SIGINT, lambda *_: app.quit())
    signal.signal(signal.SIGTERM, lambda *_: app.quit())
    panel = Controles(nodo)
    area = app.primaryScreen().availableGeometry()
    panel.move(area.right() - panel.width() - 32, area.top() + 55)
    panel.show()
    try:
        app.exec()
    finally:
        nodo.destroy_node()
        rclpy.try_shutdown()
