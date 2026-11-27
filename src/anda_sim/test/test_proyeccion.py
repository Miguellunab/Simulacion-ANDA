import numpy as np

from anda_sim.proyeccion import VistaGafas


def test_marca_proyectada_sobre_cualquier_fondo_dentro_de_la_optica():
    vista = VistaGafas(96.0, 52.0)
    fondo = np.full((len(vista.rayos), 3), 128, dtype=np.uint8)
    objetivo = vista.plano.alto // 2 * vista.plano.ancho + vista.plano.ancho // 2
    fondo[objetivo] = [86, 133, 73]
    x, y, z = vista.rayos[objetivo] * 2.0
    extremos = np.array([[x, y - 0.004, z], [x, y + 0.004, z]])
    marcas = [(extremos, 1.0, 0.004, (0, 144, 255))]

    imagen = vista.componer(fondo, np.zeros(3), np.eye(3), marcas, 1.0, False)
    np.testing.assert_array_equal(imagen[objetivo], [0, 144, 255])
    assert np.count_nonzero(np.any(imagen != fondo, axis=1)) == 1

    desplazada = vista.componer(fondo, np.array([0.0, 4.0, 0.0]), np.eye(3), marcas, 1.0, False)
    np.testing.assert_array_equal(desplazada, fondo)


def test_marco_cian_opaco_sobre_fondos_claros_y_oscuros():
    vista = VistaGafas(96.0, 52.0)
    fondo = np.full((len(vista.rayos), 3), 240, dtype=np.uint8)
    fondo[:len(fondo) // 2] = 24
    imagen = vista.componer(fondo, np.zeros(3), np.eye(3), [], 1.0, True)
    assert vista.marco.any()
    assert np.all(imagen[vista.marco] == [0, 215, 255])
    np.testing.assert_array_equal(imagen[~vista.marco], fondo[~vista.marco])
    np.testing.assert_array_equal(
        vista.componer(fondo, np.zeros(3), np.eye(3), [], 1.0, False), fondo)


def test_oclusiones_por_profundidad_conservan_la_opcion_de_diagnostico():
    vista = VistaGafas(96.0, 52.0)
    fondo = np.full((len(vista.rayos), 3), 100, dtype=np.uint8)
    pixel = vista.plano.alto // 2 * vista.plano.ancho + vista.plano.ancho // 2
    x, y, z = vista.rayos[pixel] * 2.0
    marca = (np.array([[x, y - 0.008, z], [x, y + 0.008, z]]), 1.0, 0.006, (255, 0, 0))
    profundidad = np.full(len(fondo), 3.0)
    profundidad[pixel] = 1.0
    ocultada = vista.componer(fondo, np.zeros(3), np.eye(3), [marca], 1, False, profundidad)
    np.testing.assert_array_equal(ocultada[pixel], fondo[pixel])
    diagnostico = vista.componer(fondo, np.zeros(3), np.eye(3), [marca], 1, False)
    np.testing.assert_array_equal(diagnostico[pixel], [255, 0, 0])
