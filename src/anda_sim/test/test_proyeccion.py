import numpy as np

from anda_sim.proyeccion import VistaGafas


def test_marcas_limitadas_a_proyeccion_y_suelo_visible():
    vista = VistaGafas(96.0, 52.0)
    fondo = np.full((vista.plano.alto * vista.plano.ancho, 3), 128, dtype=np.uint8)
    dentro, ocluido = np.flatnonzero(vista.apertura)[:2]
    fuera = 0
    suelo = np.array([[2.0, 0.0, 0.0], [2.0, 0.0, 0.0]])
    marca = (np.array([[2.0, -1.0], [2.0, 1.0]]), 1.0, 0.055)
    imagen = vista.componer(fondo, np.array([fuera, dentro]), suelo, [marca], 1.0, False)

    np.testing.assert_array_equal(imagen[dentro], [0, 171, 255])
    np.testing.assert_array_equal(imagen[[fuera, ocluido]], fondo[[fuera, ocluido]])
    assert np.count_nonzero(np.any(imagen != fondo, axis=1)) == 1
