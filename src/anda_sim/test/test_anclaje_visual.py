from math import atan2, cos, degrees, radians, sin, tan

import cv2
import numpy as np
import pytest

from anda_sim.anclaje_visual import AnclajeVisual, contornos_visibles
from anda_sim.odometria_visual import OdometriaVisual
from anda_sim.piso_rgb import PisoRGB, referencia_piso


def camara(x, y, giro, alabeo=0):
    """Proyección de un piso plano desde una cámara a 1,2 m de altura."""
    inclinacion = radians(30)
    giro = radians(giro)
    alabeo = radians(alabeo)
    frente = np.array([sin(giro), cos(giro), 0.0])
    derecha = np.array([cos(giro), -sin(giro), 0.0])
    vertical = np.array([0.0, 0.0, 1.0])
    abajo = -sin(inclinacion) * frente - cos(inclinacion) * vertical
    eje = cos(inclinacion) * frente - sin(inclinacion) * vertical
    rotacion = np.array([cos(alabeo) * derecha + sin(alabeo) * abajo,
                         -sin(alabeo) * derecha + cos(alabeo) * abajo, eje])
    focal = 319 / (2 * tan(radians(65) / 2))
    intrinsecos = np.array([[focal, 0, 159.5], [0, focal, 119.5], [0, 0, 1]])
    return intrinsecos @ np.column_stack((rotacion[:, :2], -rotacion @ [x, y, 1.2]))


def imagen_piso():
    ruido = np.random.default_rng(21).integers(-54, 55, (120, 160), dtype=np.int16)
    textura = cv2.resize(ruido, (320, 240), interpolation=cv2.INTER_CUBIC)
    textura = (cv2.GaussianBlur(textura, (5, 5), 0) / 1.65).astype(np.int16)
    imagen = (textura[..., None] + [156, 135, 109]).clip(0, 255).astype(np.uint8)
    imagen[:66] = (50, 87, 120)
    return imagen


def crear_anclaje(imagen, *, clahe=False):
    referencia = referencia_piso(imagen)
    piso, contornos = PisoRGB(320, 240, 1.2, 30, 65).preparar(imagen, referencia)
    return AnclajeVisual(imagen, referencia, piso, contornos, clahe=clahe)


@pytest.mark.parametrize('final', [(0.26, 0.10, 0, 0), (0, 0, 16, 0), (0, 0, 0, 13)])
@pytest.mark.parametrize('clahe', [False, True])
def test_las_marcas_siguen_el_mismo_piso_al_mover_la_camara(final, clahe):
    inicial = imagen_piso()
    anclaje = crear_anclaje(inicial, clahe=clahe)
    inversa = np.linalg.inv(camara(0, 0, 0))
    originales = np.concatenate(anclaje.contornos)
    for avance in np.linspace(0.10, 1, 10):
        verdad = camara(*(np.array(final) * avance)) @ inversa
        imagen = cv2.warpPerspective(inicial, verdad, (320, 240),
                                     borderValue=(50, 87, 120))
        marcada, mascara, cantidad = anclaje.actualizar(imagen)
        assert anclaje.localizado and cantidad > 0
        assert not (((marcada != imagen).any(axis=2)) & (mascara == 0)).any()
    calculados = np.concatenate(list(contornos_visibles(anclaje.contornos, anclaje.matriz)))
    esperados = cv2.perspectiveTransform(originales[None], verdad)[0]
    assert np.percentile(np.linalg.norm(calculados - esperados, axis=1), 90) < 3.0
    np.testing.assert_array_equal(np.concatenate(anclaje.contornos), originales)


@pytest.mark.parametrize('clahe', [False, True])
def test_perdida_no_reancla_y_recupera_las_marcas_al_volver(clahe):
    inicial = imagen_piso()
    anclaje = crear_anclaje(inicial, clahe=clahe)
    originales = np.concatenate(anclaje.contornos)
    oculta = np.full_like(inicial, (30, 70, 120))
    for _ in range(5):
        marcada, mascara, cantidad = anclaje.actualizar(oculta)
        assert not anclaje.localizado and cantidad == 0 and not mascara.any()
        np.testing.assert_array_equal(marcada, oculta)
    for _ in range(4):
        _, _, cantidad = anclaje.actualizar(inicial)
    assert anclaje.localizado and cantidad > 0
    np.testing.assert_array_equal(np.concatenate(anclaje.contornos), originales)
    np.testing.assert_allclose(
        np.concatenate(list(contornos_visibles(anclaje.contornos, anclaje.matriz))),
        originales, atol=0.5)


def test_rechaza_un_piso_sin_textura_para_el_seguimiento():
    uniforme = np.full((240, 320, 3), (156, 135, 109), dtype=np.uint8)
    with pytest.raises(ValueError, match='detalles visibles'):
        crear_anclaje(uniforme)


def test_las_marcas_ancladas_se_ocultan_sobre_objetos_neutros():
    inicial = imagen_piso()
    anclaje = crear_anclaje(inicial)
    marcada, _, _ = anclaje.actualizar(inicial)
    filas = np.flatnonzero((marcada[:, 160] != inicial[:, 160]).any(axis=1))
    fila = filas[-1]
    rueda = np.s_[fila - 7:fila + 8, 146:159]
    metal = np.s_[fila - 9:fila + 10, 167:175]
    assert np.any(marcada[rueda] != inicial[rueda])
    assert np.any(marcada[metal] != inicial[metal])

    ocupada = inicial.copy()
    ocupada[rueda] = 39
    ocupada[metal] = 235
    marcada, piso, cantidad = anclaje.actualizar(ocupada)

    assert anclaje.localizado and cantidad > 0
    for objeto in (rueda, metal):
        assert not piso[objeto].any()
        np.testing.assert_array_equal(marcada[objeto], ocupada[objeto])

    restaurada, _, _ = anclaje.actualizar(inicial)
    assert np.any(restaurada[rueda] != inicial[rueda])
    assert np.any(restaurada[metal] != inicial[metal])


def test_recupera_desde_una_vista_intermedia_sin_volver_al_encuadre_inicial():
    inicial = imagen_piso()
    anclaje = crear_anclaje(inicial)
    inversa = np.linalg.inv(camara(0, 0, 0))
    for avance in np.linspace(0, 1, 12):
        verdad = camara(0.24 * avance, 0.05 * avance, 13 * avance) @ inversa
        intermedia = cv2.warpPerspective(inicial, verdad, (320, 240),
                                          borderValue=(50, 87, 120))
        anclaje.actualizar(intermedia)
    assert anclaje.vistas
    anclaje.inicial = None
    anclaje.interrumpir()
    for _ in range(4):
        _, _, cantidad = anclaje.actualizar(intermedia)
    assert anclaje.localizado and cantidad > 0
    calculados = np.concatenate(list(contornos_visibles(anclaje.contornos, anclaje.matriz)))
    esperados = cv2.perspectiveTransform(np.concatenate(anclaje.contornos)[None], verdad)[0]
    assert np.percentile(np.linalg.norm(calculados - esperados, axis=1), 90) < 3.0


def test_odometria_visual_estima_posicion_metrica_y_giro():
    inicial = imagen_piso()
    anclaje = crear_anclaje(inicial)
    proyector = PisoRGB(320, 240, 1.2, 30, 65)
    odometria = OdometriaVisual(proyector.plano, 1.2, 30)
    inversa = np.linalg.inv(camara(0, 0, 0))
    for avance in np.linspace(0, 1, 18):
        verdad = camara(0.18 * avance, 0.25 * avance, 14 * avance, 3 * avance) @ inversa
        imagen = cv2.warpPerspective(inicial, verdad, (320, 240), borderValue=(50, 87, 120))
        anclaje.actualizar(imagen)
    pose = odometria.estimar(anclaje.observacion)
    assert pose is not None
    np.testing.assert_allclose(pose.posicion, [0.25, -0.18, 1.2], atol=0.045)
    frente = pose.rotacion[:, 2]
    assert degrees(atan2(frente[1], frente[0])) == pytest.approx(-14, abs=2)
    assert np.linalg.norm(pose.cuaternion()) == pytest.approx(1.)
