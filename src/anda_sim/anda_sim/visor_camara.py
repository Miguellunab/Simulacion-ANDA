"""Muestra la imagen real y permite elegir una referencia visual de piso."""

from math import atan2, degrees

from python_qt_binding.QtCore import QPoint, QRect, Qt, QTimer
from python_qt_binding.QtGui import QColor, QImage, QPainter, QPen, QPolygon
from python_qt_binding.QtWidgets import (
    QApplication, QHBoxLayout, QLabel, QPushButton, QSizePolicy, QVBoxLayout, QWidget,
)
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from std_srvs.srv import Trigger


class Video(QWidget):
    def __init__(self):
        super().__init__()
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.setMinimumSize(320, 240)
        self.cuadro = QImage()
        self.datos = None
        self.recuadro = None
        self.seleccionados = None
        self.confirmados = None

    def presentar(self, imagen, recuadro=None, *, seleccionados=None, confirmados=None):
        if imagen is None:
            self.cuadro = QImage()
            self.datos = None
        else:
            alto, ancho = imagen.shape[:2]
            datos = imagen.tobytes()
            self.cuadro = QImage(datos, ancho, alto, ancho * 3, QImage.Format_RGB888)
            self.datos = datos
        self.recuadro = recuadro
        self.seleccionados = seleccionados
        self.confirmados = confirmados
        self.update()

    def paintEvent(self, _evento):
        pintor = QPainter(self)
        pintor.fillRect(self.rect(), QColor('#161a21'))
        if self.cuadro.isNull():
            pintor.setPen(QColor('#e8ebf0'))
            pintor.drawText(self.rect(), Qt.AlignCenter, 'Esperando imagen de la cámara…')
        else:
            tamano = self.cuadro.size().scaled(self.size(), Qt.KeepAspectRatio)
            destino = QRect((self.width() - tamano.width()) // 2,
                            (self.height() - tamano.height()) // 2,
                            tamano.width(), tamano.height())
            pintor.drawImage(destino, self.cuadro)
            sx = tamano.width() / self.cuadro.width()
            sy = tamano.height() / self.cuadro.height()
            if self.recuadro is not None:
                x0, y0, x1, y1 = self.recuadro
                pintor.setPen(QPen(QColor('#20dbf5'), 1, Qt.DashLine))
                pintor.drawRect(destino.x() + round(x0 * sx), destino.y() + round(y0 * sy),
                                round((x1 - x0) * sx), round((y1 - y0) * sy))
            pintor.setClipRect(destino)
            for puntos, color, grosor in ((self.seleccionados, '#20dbf5', 7),
                                          (self.confirmados, '#9afa57', 4)):
                if puntos is None:
                    continue
                marcas = QPolygon([
                    QPoint(destino.x() + round((float(x) + 0.5) * sx),
                           destino.y() + round((float(y) + 0.5) * sy))
                    for x, y in puntos.reshape(-1, 2)
                ])
                pintor.setPen(QPen(QColor(color), grosor, Qt.SolidLine, Qt.RoundCap))
                pintor.drawPoints(marcas)
        pintor.end()


class VisorPuntos(QWidget):
    def __init__(self, padre):
        super().__init__(padre, Qt.Window)
        self.setWindowTitle('ANDA · Puntos de referencia')
        self.resize(560, 460)
        self.imagen = Video()
        self.estado = QLabel('')
        self.estado.setWordWrap(True)
        layout = QVBoxLayout(self)
        layout.addWidget(self.imagen, 1)
        layout.addWidget(self.estado)
        self.instante = float('-inf')

    def actualizar(self, nodo, reciente):
        if not reciente:
            if self.instante != float('-inf'):
                self.instante = float('-inf')
                self.imagen.presentar(None)
                self.estado.clear()
            return
        if nodo.recibida - self.instante < 0.05:
            return
        self.instante = nodo.recibida
        anclaje = nodo.anclaje
        seleccionados = anclaje.puntos if anclaje is not None else None
        observacion = anclaje.observacion if anclaje is not None else None
        confirmados = observacion.destino if observacion is not None else None
        self.imagen.presentar(nodo.imagen, seleccionados=seleccionados, confirmados=confirmados)
        if anclaje is None:
            self.estado.setText('Apunta al piso para tomar la referencia.')
        elif not anclaje.localizado:
            self.estado.setText('Seguimiento perdido. Esperando puntos del piso.')
        else:
            n_seleccionados = len(seleccionados) if seleccionados is not None else 0
            n_confirmados = len(confirmados) if confirmados is not None else 0
            self.estado.setText(f'Cian · {n_seleccionados} puntos seleccionados para seguir\n'
                                f'Verde · {n_confirmados} puntos confirmados en este fotograma')


class VisorCamara(QWidget):
    def __init__(self, nodo, ejecutor, app):
        super().__init__()
        self.nodo = nodo
        self.ejecutor = ejecutor
        self.app = app
        self.setWindowTitle('ANDA · Cámara real (CLAHE)' if nodo.clahe else 'ANDA · Cámara real')
        self.resize(680, 575)
        self.ultima = None
        self.respuesta = ''
        self.imagen = Video()
        self.puntos = VisorPuntos(self)
        self.estado = QLabel('')
        self.estado.setWordWrap(True)
        self.boton = QPushButton('Reiniciar anclaje y odometría aquí')
        self.boton.setEnabled(False)
        self.boton.clicked.connect(self.tomar_referencia)
        ver_puntos = QPushButton('Ver puntos de referencia')
        ver_puntos.clicked.connect(self.mostrar_puntos)
        botones = QHBoxLayout()
        botones.addWidget(self.boton)
        botones.addWidget(ver_puntos)
        layout = QVBoxLayout(self)
        layout.addWidget(self.imagen, 1)
        layout.addWidget(self.estado)
        layout.addLayout(botones)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.actualizar)
        self.timer.start(10)

    def tomar_referencia(self):
        respuesta = self.nodo.tomar_referencia(None, Trigger.Response())
        self.respuesta = '' if respuesta.success else respuesta.message

    def mostrar_puntos(self):
        self.puntos.show()
        self.puntos.raise_()
        self.puntos.activateWindow()

    def closeEvent(self, evento):
        self.puntos.close()
        super().closeEvent(evento)

    def actualizar(self):
        try:
            self.ejecutor.spin_once(timeout_sec=0)
        except (KeyboardInterrupt, ExternalShutdownException):
            self.app.quit()
            return
        if not rclpy.ok():
            self.app.quit()
            return
        reciente = self.nodo.reciente()
        self.boton.setEnabled(reciente)
        texto_boton = ('Tomar referencia del piso' if self.nodo.anclaje is None
                       else 'Reiniciar anclaje y odometría aquí')
        if self.boton.text() != texto_boton:
            self.boton.setText(texto_boton)
        if self.puntos.isVisible():
            self.puntos.actualizar(self.nodo, reciente)
        if not reciente:
            if self.ultima is not None:
                self.ultima = None
                self.imagen.presentar(None)
            self.estado.setText('')
            return
        if self.ultima is not self.nodo.marcada:
            self.ultima = self.nodo.marcada
            recuadro = self.nodo.proyector.recuadro
            if self.nodo.geometria == 'radial' and self.nodo.pose is not None:
                recuadro = None
            self.imagen.presentar(self.ultima, recuadro)
        if self.respuesta:
            estado = self.respuesta
        elif self.nodo.anclaje is None:
            indicacion = ('Apunta al piso blanco. La referencia se toma automáticamente.'
                          if self.nodo.referencia_automatica else
                          'Apunta al piso blanco despejado y pulsa Tomar referencia del piso.')
            estado = self.nodo.estado_referencia or indicacion
        elif not self.nodo.anclaje.localizado:
            estado = 'Seguimiento perdido. Vuelve a apuntar al piso de referencia.'
        elif self.nodo.geometria == 'radial':
            estado = (f'Guías radiales visibles: {self.nodo.cantidad}'
                      if self.nodo.pose is not None else 'Esperando una pose válida del piso.')
        elif self.nodo.cantidad:
            estado = (f'Marcas visibles: {self.nodo.cantidad} · '
                      f'Ancladas en el recorrido: {self.nodo.mapa.cantidad}')
        else:
            estado = 'Seguimiento activo. Las marcas están fuera de vista o cubiertas.'
        if self.nodo.pose is not None:
            x, y, z = self.nodo.pose.posicion
            frente = self.nodo.pose.rotacion[:, 2]
            giro = degrees(atan2(frente[1], frente[0]))
            estado += f'   |   X {x:+.2f} m · Y {y:+.2f} m · Altura {z:.2f} m · Giro {giro:+.0f}°'
        self.estado.setText(estado)


def mostrar(nodo):
    app = QApplication([])
    ejecutor = SingleThreadedExecutor()
    ejecutor.add_node(nodo)
    visor = VisorCamara(nodo, ejecutor, app)
    area = app.primaryScreen().availableGeometry()
    ancho = min(680, (area.width() - 48) // 2)
    alto = min(575, area.height() - 80)
    visor.resize(ancho, alto)
    visor.puntos.resize(ancho, alto)
    visor.move(area.left() + 12, area.top() + 36)
    visor.puntos.move(area.left() + ancho + 28, area.top() + 36)
    visor.show()
    if nodo.geometria == 'corredor':
        visor.puntos.show()
    try:
        app.exec()
    finally:
        ejecutor.shutdown()
