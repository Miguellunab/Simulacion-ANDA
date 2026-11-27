import numpy as np

from anda_sim.corredor import GROSOR
from anda_sim.proyeccion import VistaGafas


def test_marcas_limitadas_a_proyeccion_y_suelo_visible():
    vista = VistaGafas(96.0, 52.0)
    fondo = np.full((vista.plano.alto * vista.plano.ancho, 3), 128, dtype=np.uint8)
    dentro, ocluido = np.flatnonzero(vista.apertura)[:2]
    fuera = 0
    suelo = np.array([[2.0, 0.0, 0.0], [2.0, 0.0, 0.0]])
    marca = (np.array([[2.0, -1.0], [2.0, 1.0]]), 1.0, GROSOR)
    imagen = vista.componer(fondo, np.array([fuera, dentro]), suelo, [marca], 1.0, False)

    np.testing.assert_array_equal(imagen[dentro], [234, 40, 49])
    np.testing.assert_array_equal(imagen[[fuera, ocluido]], fondo[[fuera, ocluido]])
    assert np.count_nonzero(np.any(imagen != fondo, axis=1)) == 1


def test_marco_cian_opaco_sobre_fondos_claros_y_oscuros():
    vista = VistaGafas(96.0, 52.0)
    fondo = np.full((vista.plano.alto * vista.plano.ancho, 3), 240, dtype=np.uint8)
    fondo[:len(fondo) // 2] = 24
    sin_suelo = np.array([], dtype=int)
    vacio = np.empty((0, 3))

    imagen = vista.componer(fondo, sin_suelo, vacio, [], 1.0, True)
    assert vista.marco.any()
    assert np.all(imagen[vista.marco] == [0, 215, 255])
    np.testing.assert_array_equal(imagen[~vista.marco], fondo[~vista.marco])
    np.testing.assert_array_equal(
        vista.componer(fondo, sin_suelo, vacio, [], 1.0, False), fondo)
