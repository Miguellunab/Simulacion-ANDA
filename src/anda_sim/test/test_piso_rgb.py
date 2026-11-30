import numpy as np
import pytest

from anda_sim.piso_rgb import PisoRGB, referencia_piso


def escena():
    imagen = np.full((240, 320, 3), (156, 135, 109), dtype=np.uint8)
    imagen[:95] = (50, 87, 120)
    return imagen


def test_dibuja_solo_en_el_piso_similar_a_la_referencia():
    imagen = escena()
    proyector = PisoRGB(320, 240, 1.2, 30, 65)

    marcada, mascara, marcas = proyector.procesar(imagen, referencia_piso(imagen))

    cambios = (marcada != imagen).any(axis=-1)
    assert marcas > 0 and cambios.any()
    assert not mascara[:95].any()
    assert not (cambios & ~mascara).any()


def test_una_interrupcion_corta_el_corredor():
    imagen = escena()
    imagen[150:180] = (95, 46, 76)
    proyector = PisoRGB(320, 240, 1.2, 30, 65)

    marcada, mascara, _ = proyector.procesar(imagen, referencia_piso(imagen))

    assert not mascara[:180].any()
    np.testing.assert_array_equal(marcada[:180], imagen[:180])


def test_sin_referencia_o_si_la_muestra_deja_de_coincidir():
    imagen = escena()
    proyector = PisoRGB(320, 240, 1.2, 30, 65)
    referencia = referencia_piso(imagen)
    imagen[185:] = (50, 90, 150)

    for actual in (None, referencia):
        marcada, mascara, marcas = proyector.procesar(imagen, actual)
        assert marcas == 0 and not mascara.any()
        np.testing.assert_array_equal(marcada, imagen)


def test_rechaza_una_referencia_oscura():
    with pytest.raises(ValueError, match='suficiente luz'):
        referencia_piso(np.zeros((240, 320, 3), dtype=np.uint8))


def test_la_sombra_no_interrumpe_el_piso_blanco_y_el_color_si():
    imagen = np.full((240, 320, 3), (222, 219, 215), dtype=np.uint8)
    imagen[120:170] = (63, 68, 73)
    imagen[:90] = (25, 85, 145)
    proyector = PisoRGB(320, 240, 1.2, 30, 65)
    _, mascara, cantidad = proyector.procesar(imagen, referencia_piso(imagen))
    assert cantidad > 0 and mascara[135:155, 140:180].all()
    assert not mascara[:90].any()
    assert np.all(np.abs(np.array(referencia_piso(imagen, mascara)) - 128) < 6)
