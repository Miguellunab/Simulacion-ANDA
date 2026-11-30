"""Banco cenital de la geometría radial con controles de pose simulada."""

from argparse import ArgumentParser
from math import cos, isfinite, radians, sin

from python_qt_binding.QtCore import QPointF, QRectF, Qt
from python_qt_binding.QtGui import QColor, QPainter, QPen, QPolygonF
from python_qt_binding.QtWidgets import (
    QApplication, QCheckBox, QComboBox, QFormLayout, QHBoxLayout, QLabel, QPushButton,
    QSlider, QVBoxLayout, QWidget,
)

from .radial import ConfiguracionRadial, MallaRadial, mirada_horizontal


MODOS = {'final': 'Visualización final', 'lineas': 'Depuración de líneas',
         'malla': 'Depuración de malla'}
CONTROLES = (
    ('Posición X', -300, 300, 0, 100, 'm'),
    ('Posición Y', -300, 300, 0, 100, 'm'),
    ('Altura', 50, 250, 165, 100, 'm'),
    ('Giro horizontal', -180, 180, 0, 1, '°'),
    ('Inclinación hacia abajo', -90, 90, 32, 1, '°'),
)
RECORRIDO = max(max(abs(inicio), abs(fin)) / escala
                for _, inicio, fin, _, escala, _ in CONTROLES[:2])


class PlanoRadial(QWidget):
    def __init__(self, malla, grosor, color):
        super().__init__()
        self.malla = malla
        self.grosor = grosor
        self.color = color
        self.muestras = None
        self.setMinimumSize(450, 420)

    def presentar(self, posicion, mirada, modo):
        self.posicion = posicion
        self.mirada = mirada
        self.modo = modo
        self.lineas = self.malla.lineas(posicion, mirada)
        if modo == 'malla' and self.muestras is None:
            self.muestras = QPolygonF([
                self.punto(punto) for _, radio in self.malla.referencias
                for punto in self.malla.puntos(radio)
            ])
        self.update()

    @staticmethod
    def punto(punto):
        return QPointF(punto[0], punto[1])

    @staticmethod
    def trazo(pintor, color, ancho):
        lapiz = QPen(QColor(color))
        lapiz.setWidthF(ancho)
        lapiz.setCosmetic(True)
        lapiz.setCapStyle(Qt.FlatCap)
        pintor.setPen(lapiz)

    def paintEvent(self, _evento):
        pintor = QPainter(self)
        pintor.fillRect(self.rect(), QColor('#171d25'))
        pintor.setRenderHint(QPainter.Antialiasing)
        alcance = max(self.malla.configuracion.radio_maximo
                      + self.malla.configuracion.longitud / 2, RECORRIDO + 1.0)
        escala = (min(self.width(), self.height()) - 32) / (2 * alcance)
        pintor.translate(self.width() / 2, self.height() / 2)
        pintor.scale(escala, -escala)

        if self.modo == 'malla':
            self.trazo(pintor, '#384958', 1)
            x, y, _ = self.malla.centro
            for _, radio in self.malla.referencias:
                pintor.drawEllipse(QRectF(x - radio, y - radio, 2 * radio, 2 * radio))
            self.trazo(pintor, '#7593aa', 2.5)
            pintor.drawPoints(self.muestras)
            self.trazo(pintor, '#ffe096', 9)
            pintor.drawPoint(self.punto(self.malla.centro))

        self.trazo(pintor, self.color, self.grosor * escala)
        for linea in self.lineas:
            pintor.drawLine(self.punto(linea.inicio), self.punto(linea.fin))

        if self.modo == 'malla':
            self.trazo(pintor, '#ffe096', 6)
            for linea in self.lineas:
                pintor.drawPoint(self.punto(linea.tangencia))
        if self.modo != 'final':
            self.dibujar_camara(pintor)
        pintor.end()

    def dibujar_camara(self, pintor):
        camara = self.punto(self.posicion)
        self.trazo(pintor, '#62e1d3', 2)
        pintor.drawEllipse(camara, 0.083, 0.083)
        if self.mirada is None:
            return
        vx, vy = self.mirada
        frente = QPointF(vx, vy)
        lateral = QPointF(-vy, vx)
        punta = camara + frente * 0.75
        pintor.drawLine(camara, punta)
        pintor.drawLine(punta, punta - frente * 0.16 + lateral * 0.095)
        pintor.drawLine(punta, punta - frente * 0.16 - lateral * 0.095)


class VisorRadial(QWidget):
    def __init__(self, configuracion, grosor, color, modo):
        super().__init__()
        self.setWindowTitle('ANDA · Geometría radial')
        self.resize(920, 650)
        self.plano = PlanoRadial(MallaRadial((0., 0., 1.65), configuracion), grosor, color)
        self.deslizadores = []
        panel = QWidget()
        formulario = QFormLayout(panel)
        self.modo = QComboBox()
        for clave, etiqueta in MODOS.items():
            self.modo.addItem(etiqueta, clave)
        self.modo.setCurrentIndex(self.modo.findData(modo))
        formulario.addRow('Vista', self.modo)

        for nombre, inicio, fin, valor, escala, unidad in CONTROLES:
            deslizador = QSlider(Qt.Horizontal)
            deslizador.setRange(inicio, fin)
            deslizador.setValue(valor)
            deslizador.setAccessibleName(nombre)
            lectura = QLabel()
            lectura.setMinimumWidth(57)
            fila = QHBoxLayout()
            fila.addWidget(deslizador, 1)
            fila.addWidget(lectura)
            formulario.addRow(nombre, fila)
            self.deslizadores.append((deslizador, lectura, escala, unidad))
            deslizador.valueChanged.connect(self.actualizar)

        self.seguimiento = QCheckBox('Pose disponible')
        self.seguimiento.setChecked(True)
        formulario.addRow(self.seguimiento)
        restablecer = QPushButton('Restablecer pose')
        formulario.addRow(restablecer)
        self.estado = QLabel()
        formulario.addRow(self.estado)

        layout = QHBoxLayout(self)
        layout.addWidget(self.plano, 2)
        layout.addWidget(panel, 1)
        self.modo.currentIndexChanged.connect(self.actualizar)
        self.seguimiento.toggled.connect(self.actualizar)
        restablecer.clicked.connect(self.restablecer)
        self.actualizar()

    def restablecer(self):
        for (control, _, _, _), (_, _, _, valor, _, _) in zip(self.deslizadores, CONTROLES):
            control.blockSignals(True)
            control.setValue(valor)
            control.blockSignals(False)
        self.seguimiento.setChecked(True)
        self.actualizar()

    def actualizar(self):
        valores = []
        for control, etiqueta, escala, unidad in self.deslizadores:
            valor = control.value() / escala
            valores.append(valor)
            etiqueta.setText(f'{valor:.{2 if escala == 100 else 0}f} {unidad}')
        x, y, altura, giro, inclinacion = valores
        giro, inclinacion = radians(giro), radians(inclinacion)
        frente = (cos(giro) * cos(inclinacion), sin(giro) * cos(inclinacion), -sin(inclinacion))
        seguimiento = self.seguimiento.isChecked()
        minimo = self.plano.malla.configuracion.minimo_horizontal
        mirada = mirada_horizontal(frente, minimo) if seguimiento else None
        modo = self.modo.currentData()
        self.plano.presentar((x, y, altura), mirada, modo)
        self.estado.setVisible(modo != 'final')
        if not seguimiento:
            self.estado.setText('Pose no disponible')
        elif mirada is None:
            self.estado.setText('Mirada demasiado vertical')
        else:
            self.estado.setText(f'Líneas visibles: {len(self.plano.lineas)}')


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument('--modo', choices=MODOS, default='final')
    parser.add_argument('--color', default='#ea2831')
    parser.add_argument('--grosor', type=float, default=0.067)
    defaults = ConfiguracionRadial()
    for nombre in ('separacion_radial', 'separacion_lineas', 'separacion_puntos', 'radio_maximo',
                   'max_referencias', 'longitud', 'max_lineas', 'minimo_horizontal'):
        defecto = getattr(defaults, nombre)
        parser.add_argument('--' + nombre.replace('_', '-'), type=type(defecto), default=defecto)
    opciones = vars(parser.parse_args())
    modo, color, grosor = (opciones.pop(nombre) for nombre in ('modo', 'color', 'grosor'))
    if not QColor(color).isValid() or not isfinite(grosor) or grosor <= 0:
        parser.error('Indica un color válido y un grosor positivo y finito.')
    try:
        configuracion = ConfiguracionRadial(**opciones)
    except ValueError as error:
        parser.error(str(error))
    app = QApplication([])
    visor = VisorRadial(configuracion, grosor, color, modo)
    visor.show()
    app.exec()
