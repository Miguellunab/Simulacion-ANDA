from math import cos, dist, radians, sin, tau

import numpy as np
import pytest

from anda_sim.radial import ConfiguracionRadial, MallaRadial, mirada_horizontal


TOLERANCIA = 1e-12


def frente(giro, inclinacion):
    yaw, pitch = radians(giro), radians(inclinacion)
    return cos(yaw) * cos(pitch), sin(yaw) * cos(pitch), -sin(pitch)


@pytest.mark.parametrize('giro', [0, 15, -15, 45, -45, 90, -90, 180, -180])
@pytest.mark.parametrize('inclinacion', [-60, 0, 32, 75])
def test_segmentos_tangentes_perpendiculares_sobre_el_suelo(giro, inclinacion):
    config = ConfiguracionRadial(separacion_radial=0.25, separacion_lineas=0.75)
    posicion = (0.8, -0.2, 1.5)
    malla = MallaRadial((0.4, -0.5, 1.9), config)
    mirada = mirada_horizontal(frente(giro, inclinacion), config.minimo_horizontal)
    lineas = malla.lineas(posicion, mirada)

    assert malla.centro == (0.4, -0.5, 0.0)
    assert len(lineas) >= 3
    assert all(linea.indice % 3 == 0 for linea in lineas)
    for linea in lineas:
        a, b, p = np.array((linea.inicio, linea.fin, linea.tangencia))
        radio = linea.indice * config.separacion_radial
        assert a[2] == b[2] == p[2] == 0.0
        assert np.dot(b[:2] - a[:2], mirada) == pytest.approx(0.0, abs=TOLERANCIA)
        assert dist(a, b) == pytest.approx(config.longitud, abs=TOLERANCIA)
        np.testing.assert_allclose((a + b) / 2, p, rtol=0, atol=TOLERANCIA)
        assert dist(p, malla.centro) == pytest.approx(radio, abs=TOLERANCIA)
        assert np.dot(p[:2] - posicion[:2], mirada) > 0
    separaciones = [dist(a.tangencia, b.tangencia) for a, b in zip(lineas, lineas[1:])]
    assert separaciones == pytest.approx([config.separacion_lineas] * len(separaciones))


def test_reposo_traslacion_y_recuperacion_conservan_las_referencias():
    config = ConfiguracionRadial()
    malla = MallaRadial((0, 0, 1.65), config)
    posicion = (0, 0, 1.65)
    mirada = mirada_horizontal(frente(0, 32), config.minimo_horizontal)
    iniciales = malla.lineas(posicion, mirada)

    assert malla.lineas(posicion, mirada) == iniciales
    assert malla.lineas((0, 1.5, 2.0), mirada) == iniciales
    assert malla.lineas((0.7, 0, 1.65), mirada) == iniciales[1:]
    assert malla.lineas((-0.5, 0, 1.65), mirada) == iniciales
    assert mirada_horizontal((0, 0, -1), config.minimo_horizontal) is None
    assert mirada_horizontal((float('nan'), 0, 1), config.minimo_horizontal) is None
    assert malla.lineas(posicion, None) == ()
    assert malla.lineas(posicion, mirada) == iniciales


def test_muestras_de_cada_circunferencia_y_limites():
    config = ConfiguracionRadial(separacion_radial=0.4, separacion_lineas=0.8,
                                 separacion_puntos=0.18, radio_maximo=2,
                                 max_referencias=4, max_lineas=1)
    malla = MallaRadial((1, 2, 3), config)

    assert len(malla.referencias) == 4
    assert len(malla.lineas((1, 2, 3), (1, 0))) == 1
    for indice, radio in malla.referencias:
        puntos = tuple(malla.puntos(radio))
        assert radio == pytest.approx(indice * 0.4)
        assert len(puntos) >= 3
        assert len(set(puntos)) == len(puntos)
        assert all(punto[2] == 0 and dist(punto, malla.centro) == pytest.approx(radio)
                   for punto in puntos)
        arco = tau * radio / len(puntos)
        assert arco <= config.separacion_puntos
        assert arco > config.separacion_puntos * 0.9


@pytest.mark.parametrize('invalido', [
    {'separacion_radial': 0}, {'separacion_lineas': 0.5}, {'separacion_puntos': 1e-7},
    {'max_referencias': 0}, {'max_lineas': 129}, {'minimo_horizontal': 1.2},
    {'radio_maximo': float('inf')},
])
def test_rechaza_configuraciones_invalidas(invalido):
    with pytest.raises(ValueError):
        ConfiguracionRadial(**invalido)


def test_visor_alterna_depuracion_y_recupera_pose(monkeypatch):
    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    from python_qt_binding.QtWidgets import QApplication

    from anda_sim.visor_radial import VisorRadial

    app = QApplication.instance() or QApplication([])
    visor = VisorRadial(ConfiguracionRadial(), 0.067, '#ea2831', 'final')
    visor.show()
    try:
        app.processEvents()
        final = visor.plano.grab().toImage()
        assert not final.isNull()
        assert visor.plano.muestras is None and not visor.estado.isVisible()
        iniciales = visor.plano.lineas

        visor.modo.setCurrentIndex(visor.modo.findData('malla'))
        app.processEvents()
        muestras = visor.plano.muestras
        assert len(muestras) > 0 and visor.estado.isVisible()
        assert visor.plano.grab().toImage() != final
        visor.deslizadores[3][0].setValue(90)
        assert visor.plano.lineas != iniciales and visor.plano.muestras is muestras

        visor.modo.setCurrentIndex(visor.modo.findData('lineas'))
        visor.seguimiento.setChecked(False)
        assert not visor.plano.lineas and visor.estado.text() == 'Pose no disponible'
        visor.seguimiento.setChecked(True)
        assert visor.plano.lineas
        visor.deslizadores[4][0].setValue(90)
        assert not visor.plano.lineas

        visor.restablecer()
        visor.modo.setCurrentIndex(visor.modo.findData('final'))
        app.processEvents()
        assert visor.plano.lineas == iniciales
        assert visor.plano.grab().toImage() == final
    finally:
        visor.close()
