"""Panel de pose para la persona simulada."""

import json
import os
import signal
from time import monotonic_ns

from geometry_msgs.msg import TwistStamped
import rclpy
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from rclpy.signals import SignalHandlerOptions
from python_qt_binding.QtCore import QEvent, Qt, QTimer
from python_qt_binding.QtGui import QColor
from python_qt_binding.QtWidgets import (
    QApplication, QCheckBox, QColorDialog, QComboBox, QFormLayout, QHBoxLayout, QLabel,
    QPushButton, QScrollArea, QSlider, QTabWidget, QVBoxLayout, QWidget,
)
from std_msgs.msg import String

from .ajustes import (
    ANCLAJE, CABEZA, CAMARAS, LINEAS, MODOS, PERCEPCION, PERCEPTORES, POSE, SENSORES, VISTA,
)
from .geometria import COLOR_MARCA, METRICAS_LINEAS, METRICAS_SENSOR, METRICAS_SUELO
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
        self.metricas = {}

        self.setWindowTitle('ANDA · Movimiento')
        self.resize(675, 485)
        panel = QVBoxLayout(self)
        cabecera_modo = QHBoxLayout()
        cabecera_modo.addWidget(QLabel('Modo de asistencia:'))
        self.perceptor = QComboBox()
        self.perceptor.addItem('Básico V1 · Estable (interiores)', 'basico_v1')
        self.perceptor.addItem('Avanzado · Fase 2C (híbrido + 6DoF)', 'fase2c')
        self.perceptor.addItem('Investigación · Codex Fase 2B', 'codex')
        self.perceptor.setCurrentIndex(
            max(0, self.perceptor.findData(nodo.get_parameter('perceptor').value)))
        cabecera_modo.addWidget(self.perceptor, 1)
        panel.addLayout(cabecera_modo)
        instrucciones = QLabel('Con este panel activo, usa WASD para caminar.')
        panel.addWidget(instrucciones)
        pestanas = QTabWidget()
        pestanas.tabBar().setStyleSheet('QTabBar::tab { padding: 5px 6px; }')
        panel.addWidget(pestanas)
        formularios = {}
        for titulo, ajustes in (('Movimiento', POSE), ('Cabeza', CABEZA), ('Anclaje', ANCLAJE),
                                ('Líneas', LINEAS), ('Cámara', PERCEPCION),
                                ('Sensores', SENSORES), ('Vista', VISTA), ('Métricas', {})):
            pagina = QWidget()
            formulario = QFormLayout(pagina)
            formularios[titulo] = formulario
            desplazamiento = QScrollArea()
            desplazamiento.setWidgetResizable(True)
            desplazamiento.setWidget(pagina)
            pestanas.addTab(desplazamiento, titulo)
            for parametro, ajuste in ajustes.items():
                self.agregar(formulario, parametro, ajuste)

        self.escenario = QComboBox()
        self.escenario.addItem('Interior · Casa', 'interior')
        self.escenario.addItem('Exterior · Parque', 'exterior')
        self.escenario.addItem('Desafío · Escalón y plataforma', 'estres')
        self.escenario.addItem('Laboratorio · Puerta, rampa y mesa', 'laboratorio')
        self.escenario.setCurrentIndex(self.escenario.findData(nodo.get_parameter('escenario').value))
        formularios['Movimiento'].insertRow(0, 'Escenario', self.escenario)
        self.marcha_independiente = QCheckBox('Marcha independiente de la mirada')
        formularios['Movimiento'].insertRow(1, self.marcha_independiente)
        control_rumbo = self.deslizadores['rumbo_marcha_deg'][0]
        control_rumbo.setEnabled(False)
        self.marcha_independiente.toggled.connect(control_rumbo.setEnabled)
        self.modo = QComboBox()
        self.modo.addItem('Anclaje adaptativo', 'anclado')
        self.modo.addItem('Dinámico por captura', 'dinamico')
        self.modo.setCurrentIndex(self.modo.findData(nodo.get_parameter('modo').value))
        formularios['Anclaje'].insertRow(0, 'Modo de líneas', self.modo)
        self.fuente_rumbo = QComboBox()
        for nombre, valor in (('Automático', 'auto'), ('Desplazamiento y corredor', 'estimado'),
                              ('Mirada', 'mirada')):
            self.fuente_rumbo.addItem(nombre, valor)
        formularios['Anclaje'].insertRow(1, 'Fuente del rumbo', self.fuente_rumbo)
        self.camara = QComboBox()
        self.camara.addItem('Percepción · XYZ y RGB', 'percepcion')
        self.camara.addItem('Ideal · Etiquetas de referencia', 'ideal')
        self.camara.setCurrentIndex(self.camara.findData(nodo.get_parameter('camara').value))
        formularios['Cámara'].insertRow(0, 'Cámara', self.camara)
        self.memoria_6dof = QCheckBox('Memoria espacial 6DoF (estabilidad)')
        self.memoria_6dof.setChecked(True)
        self.memoria_6dof.setEnabled(self.perceptor.currentData() in ('basico_v1', 'fase2c'))
        self.perceptor.currentIndexChanged.connect(
            lambda: self.memoria_6dof.setEnabled(
                self.perceptor.currentData() in ('basico_v1', 'fase2c')))
        formularios['Cámara'].insertRow(1, self.memoria_6dof)
        self.filtro_verde = QCheckBox('Excluir superficies con predominio de verde')
        self.filtro_verde.setChecked(True)
        formularios['Cámara'].addRow(self.filtro_verde)
        self.exigir_cesped = QCheckBox('Exigir evidencia de césped para confirmar el sendero')
        formularios['Cámara'].addRow(self.exigir_cesped)
        self.color = QColor(*COLOR_MARCA)
        self.boton_color = QPushButton()
        self.boton_color.clicked.connect(self.elegir_color)
        self.mostrar_color()
        formularios['Líneas'].insertRow(0, 'Color', self.boton_color)
        restablecer = QPushButton('Restablecer sensores')
        restablecer.clicked.connect(lambda: self.restablecer(SENSORES))
        formularios['Sensores'].addRow(restablecer)
        self.lecturas = QLabel('Esperando muestras…')
        self.lecturas.setWordWrap(True)
        formularios['Métricas'].addRow(self.lecturas)
        for tema in (METRICAS_SENSOR, METRICAS_LINEAS, METRICAS_SUELO):
            nodo.create_subscription(String, tema,
                                     lambda msg, tema=tema: self.recibir_metrica(tema, msg), 5)
        self.marco_pov = QCheckBox('Mostrar borde de proyección')
        self.marco_pov.setChecked(True)
        formularios['Vista'].addRow(self.marco_pov)
        self.oclusiones = QCheckBox('Ocultar marcas detrás de superficies')
        self.oclusiones.setChecked(True)
        formularios['Vista'].addRow(self.oclusiones)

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
        self.restablecer(POSE)
        self.tracking.setChecked(True)

    def restablecer(self, ajustes):
        for parametro, ajuste in ajustes.items():
            control, escala = self.deslizadores[parametro]
            control.setValue(round(ajuste.defecto * escala))

    def elegir_color(self):
        color = QColorDialog.getColor(self.color, self, 'Color de las marcas')
        if color.isValid():
            self.color = color
            self.mostrar_color()

    def mostrar_color(self):
        color = self.color.name()
        texto = '#111111' if self.color.lightness() > 135 else '#ffffff'
        self.boton_color.setText(color.upper())
        self.boton_color.setStyleSheet(f'background-color: {color}; color: {texto}')

    def recibir_metrica(self, tema, mensaje):
        datos = json.loads(mensaje.data)
        if 'latencia_ms' in datos:
            datos['ultima_latencia_ms'] = datos['latencia_ms']
        elif tema == METRICAS_LINEAS:
            datos['ultima_latencia_ms'] = self.metricas.get(tema, {}).get('ultima_latencia_ms')
        if 'procesamiento_ms' in datos:
            datos['ultimo_proceso_ms'] = datos['procesamiento_ms']
        elif tema == METRICAS_LINEAS:
            datos['ultimo_proceso_ms'] = self.metricas.get(tema, {}).get('ultimo_proceso_ms')
        self.metricas[tema] = datos

    def mostrar_metricas(self):
        sensor = self.metricas.get(METRICAS_SENSOR, {})
        lineas = self.metricas.get(METRICAS_LINEAS, {})
        suelo = self.metricas.get(METRICAS_SUELO, {})
        if sensor.get('ultima_captura_ns') is None or (
                sensor['ultima_captura_ns'] - suelo.get('captura_ns', 0) > 1_500_000_000):
            suelo = {}

        def valor(datos, campo, unidad, factor=1):
            numero = datos.get(campo)
            return '—' if numero is None else f'{numero * factor:.1f} {unidad}'

        seguimiento = 'Activo' if sensor.get('seguimiento') else 'Interrumpido'
        mem_txt = 'sí' if lineas.get('memoria_6dof') else 'no'
        etiquetas_modo = {
            'basico_v1': 'Básico V1',
            'fase2c': 'Avanzado 2C',
            'codex': 'Codex 2B',
        }
        modo_txt = etiquetas_modo.get(lineas.get('perceptor'), str(lineas.get('perceptor', '—')))
        if 'procesamiento_ms' in lineas:
            lineas['ultimo_proceso_ms'] = lineas['procesamiento_ms']
        self.lecturas.setText('\n'.join((
            f'Seguimiento: {seguimiento}   ·   Marcas: {lineas.get("marcas", "—")}',
            f'Asistencia: {modo_txt} (mem 6DoF: {mem_txt})   ·   '
            f'Estado: {lineas.get("estado", "—").replace("_", " ")}',
            'Precisión / recuperación de suelo: '
            f'{valor(suelo, "precision", "%", 100)} / {valor(suelo, "recall_total", "%", 100)}',
            f'Proceso / latencia última captura: '
            f'{valor(lineas, "ultimo_proceso_ms", "ms")} / '
            f'{valor(lineas, "ultima_latencia_ms", "ms")}',
            f'Error de posición / orientación: {valor(sensor, "error_posicion_cm", "cm")} / '
            f'{valor(sensor, "error_orientacion_deg", "°")}',
            f'Error de registro de marcas: {valor(sensor, "error_registro_cm", "cm")}',
            f'Huella no transitable: {valor(sensor, "fraccion_no_transitable", "%", 100)}',
        )))

    def actualizar(self):
        if not rclpy.ok():
            self.close()
            return
        for _ in range(6):
            rclpy.spin_once(self.nodo, timeout_sec=0)
        self.publicar_marcha()
        valores = {nombre: control.value() / escala
                   for nombre, (control, escala) in self.deslizadores.items()}
        lineas = {nombre: valores.pop(nombre) for nombre in ANCLAJE | LINEAS | PERCEPCION}
        lineas['modo'] = self.modo.currentData()
        lineas['perceptor'] = self.perceptor.currentData()
        lineas['memoria_6dof'] = self.memoria_6dof.isChecked()
        lineas['color'] = self.color.name()
        lineas['filtro_verde'] = self.filtro_verde.isChecked()
        lineas['exigir_cesped'] = self.exigir_cesped.isChecked()
        lineas['fuente_rumbo'] = self.fuente_rumbo.currentData()
        valores['escenario'] = self.escenario.currentData()
        valores['camara'] = self.camara.currentData()
        valores['tracking'] = self.tracking.isChecked()
        valores['reinicio'] = self.reinicio
        valores['mostrar_marco'] = self.marco_pov.isChecked()
        valores['marcha_independiente'] = self.marcha_independiente.isChecked()
        valores['ocultar_oclusiones'] = self.oclusiones.isChecked()
        estados = [self.enviar('escena', valores), self.enviar('lineas', lineas)]
        self.estado.setText('Simulación conectada' if not any(estados) else ' · '.join(filter(None, estados)))
        self.mostrar_metricas()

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
    nodo.declare_parameter('camara', CAMARAS[0])
    nodo.declare_parameter('perceptor', PERCEPTORES[0])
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
