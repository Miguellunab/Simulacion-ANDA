"""Panel de pose para la persona simulada."""

import os
import signal
from math import hypot

import rclpy
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from rclpy.signals import SignalHandlerOptions
from python_qt_binding.QtCore import QEvent, Qt, QTimer
from python_qt_binding.QtWidgets import (
    QApplication, QCheckBox, QComboBox, QFormLayout, QHBoxLayout, QLabel, QPushButton,
    QSlider, QVBoxLayout, QWidget,
)

from .escena import POSE_INICIAL
from .recorridos import RAMAS, RECORRIDOS


TECLAS_MARCHA = {
    Qt.Key_W: (1, 0), Qt.Key_S: (-1, 0), Qt.Key_A: (0, 1), Qt.Key_D: (0, -1),
}
PASO_TECLADO_M = 0.06


class Controles(QWidget):
    def __init__(self, nodo):
        super().__init__()
        self.nodo = nodo
        self.cliente = AsyncParameterClient(nodo, '/anda_escena')
        self.enviados = {}
        self.pendiente = None
        self.deslizadores = {}
        self.teclas_pulsadas = set()

        self.setWindowTitle('ANDA · Movimiento')
        self.resize(385, 367)
        panel = QVBoxLayout(self)
        instrucciones = QLabel('Con este panel activo, usa WASD para caminar.\nAjusta la mirada y la altura con los deslizadores.')
        panel.addWidget(instrucciones)
        formulario = QFormLayout()
        panel.addLayout(formulario)

        self.escenario = QComboBox()
        self.escenario.addItem('Interior · Casa', 'interior')
        self.escenario.addItem('Exterior · Parque', 'exterior')
        self.escenario.setCurrentIndex(self.escenario.findData(nodo.get_parameter('escenario').value))
        formulario.addRow('Escenario', self.escenario)
        self.ramal = QComboBox()
        for rama in RAMAS:
            self.ramal.addItem(rama.capitalize(), rama)
        formulario.addRow('Caminar por', self.ramal)
        self.agregar(formulario, 'avance_m', 'Distancia recorrida', 0.0, 16.0, 'm')
        self.agregar(formulario, 'lateral_m', 'Desplazamiento lateral', -2.4, 2.4, 'm')
        self.agregar(formulario, 'altura_m', 'Altura de las gafas', 0.75, 2.25, 'm')
        self.agregar(formulario, 'inclinacion_deg', 'Mirar hacia abajo', 0, 75, '°')
        self.agregar(formulario, 'giro_deg', 'Girar la mirada', -180, 180, '°')

        marcha = QHBoxLayout()
        panel.addLayout(marcha)
        for texto, cambio in [('Retroceder', -0.16), ('Caminar hacia delante', 0.16)]:
            boton = QPushButton(texto)
            boton.setAutoRepeat(True)
            boton.setAutoRepeatInterval(120)
            boton.clicked.connect(lambda _, paso=cambio: self.caminar(paso))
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
        self.escenario.currentIndexChanged.connect(self.cambiar_escena)
        self.ramal.currentIndexChanged.connect(self.actualizar_distancia_maxima)
        self.actualizar_distancia_maxima()
        QApplication.instance().installEventFilter(self)
        self.temporizador.start(50)

    def eventFilter(self, objeto, evento):
        tipo = evento.type()
        if objeto is self and tipo in (QEvent.WindowDeactivate, QEvent.Hide):
            self.teclas_pulsadas.clear()
        if (tipo in (QEvent.KeyPress, QEvent.KeyRelease) and isinstance(objeto, QWidget)
                and objeto.window() is self and evento.key() in TECLAS_MARCHA):
            if (tipo == QEvent.KeyPress
                    and evento.modifiers() & (Qt.ControlModifier | Qt.AltModifier | Qt.MetaModifier)):
                return super().eventFilter(objeto, evento)
            if not evento.isAutoRepeat():
                tecla = evento.key()
                if tipo == QEvent.KeyPress:
                    self.teclas_pulsadas.add(tecla)
                    self.mover_con_teclado()
                else:
                    self.teclas_pulsadas.discard(tecla)
            return True
        return super().eventFilter(objeto, evento)

    def mover_con_teclado(self):
        avance = sum(TECLAS_MARCHA[tecla][0] for tecla in self.teclas_pulsadas)
        lateral = sum(TECLAS_MARCHA[tecla][1] for tecla in self.teclas_pulsadas)
        escala = PASO_TECLADO_M / max(1, hypot(avance, lateral))
        self.caminar(avance * escala)
        self.desplazar('lateral_m', lateral * escala)

    def cambiar_escena(self):
        self.ramal.setCurrentIndex(0)
        self.actualizar_distancia_maxima()
        self.reiniciar()

    def actualizar_distancia_maxima(self):
        ruta = RECORRIDOS[self.escenario.currentData()].ramas[self.ramal.currentData()]
        control, escala = self.deslizadores['avance_m']
        control.setMaximum(int(ruta.longitud * escala))

    def agregar(self, formulario, parametro, titulo, minimo, maximo, unidad):
        escala = 100 if unidad == 'm' else 1
        control = QSlider(Qt.Horizontal)
        control.setRange(round(minimo * escala), round(maximo * escala))
        control.setValue(round(POSE_INICIAL[parametro] * escala))
        control.setAccessibleName(titulo)
        valor = QLabel()
        valor.setMinimumWidth(62)

        def mostrar(numero):
            decimales = 2 if unidad == 'm' else 0
            valor.setText(f'{numero / escala:.{decimales}f} {unidad}')

        mostrar(control.value())
        control.valueChanged.connect(mostrar)
        fila = QHBoxLayout()
        fila.addWidget(control, 1)
        fila.addWidget(valor)
        formulario.addRow(titulo, fila)
        self.deslizadores[parametro] = control, escala

    def caminar(self, paso):
        self.desplazar('avance_m', paso)

    def desplazar(self, parametro, paso):
        control, escala = self.deslizadores[parametro]
        control.setValue(control.value() + round(paso * escala))

    def reiniciar(self):
        self.teclas_pulsadas.clear()
        for parametro, (control, escala) in self.deslizadores.items():
            control.setValue(round(POSE_INICIAL[parametro] * escala))
        self.tracking.setChecked(True)

    def actualizar(self):
        if not rclpy.ok():
            self.close()
            return
        if self.teclas_pulsadas:
            self.mover_con_teclado()
        rclpy.spin_once(self.nodo, timeout_sec=0)
        if not self.cliente.services_are_ready():
            self.estado.setText('Esperando la escena…')
            self.enviados = {}
            self.pendiente = None
            return
        if self.pendiente is not None:
            if not self.pendiente.done():
                return
            respuesta = self.pendiente.result()
            self.pendiente = None
            if respuesta is None or not respuesta.result.successful:
                self.estado.setText('La escena no aceptó la pose.')
                self.enviados = {}
                return

        self.estado.setText('Escena conectada')
        valores = {nombre: control.value() / escala
                   for nombre, (control, escala) in self.deslizadores.items()}
        valores['escenario'] = self.escenario.currentData()
        valores['ramal'] = self.ramal.currentData()
        valores['tracking'] = self.tracking.isChecked()
        if valores != self.enviados:
            self.pendiente = self.cliente.set_parameters_atomically([
                Parameter(nombre, value=valor) for nombre, valor in valores.items()
            ])
            self.enviados = valores


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    nodo = rclpy.create_node('anda_controles')
    nodo.declare_parameter('escenario', 'interior')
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
