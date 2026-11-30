from math import cos, radians, sin

import cv2
import numpy as np

from anda_sim.anclaje_visual import AnclajeVisual
from anda_sim.mapa_marcas import MapaMarcas
from anda_sim.odometria_visual import OdometriaVisual, PoseOptica
from anda_sim.piso_rgb import PisoRGB, referencia_piso

from test_anclaje_visual import camara


def plano():
    rng = np.random.default_rng(178)
    ruido = rng.integers(130, 235, (470, 260), dtype=np.uint8)
    gris = cv2.GaussianBlur(ruido, (3, 3), 0)
    gris[:, ::33] -= 40
    gris[::33] -= 40
    return np.repeat(gris[..., None], 3, axis=2)


def cuadro(textura, avance, giro=0):
    metros = np.array([[.023, 0., -3.], [0., .023, -1.], [0., 0., 1.]])
    return cv2.warpPerspective(textura, camara(0., avance, giro) @ metros, (320, 240),
                               borderValue=(60, 90, 140))


def marcas_del_mapa(mapa):
    return [m for sector in mapa.sectores.values() for m in sector]


def test_el_recorrido_crece_mas_alla_de_la_primera_vista_con_odom_y_seguimiento():
    textura = plano()
    inicial = cuadro(textura, 0.)
    referencia = referencia_piso(inicial)
    proyector = PisoRGB(320, 240, 1.2, 30, 65)
    piso, contornos = proyector.preparar(inicial, referencia)
    anclaje = AnclajeVisual(inicial, referencia, piso, contornos)
    odometria = OdometriaVisual(proyector.plano, 1.2, 30)
    mapa = MapaMarcas(odometria.piso_desde_imagen, contornos)
    originales = [(m, m.contorno.copy()) for m in marcas_del_mapa(mapa)]
    extremo_inicial = max(m.centro[0] for m, _ in originales)
    for i, avance in enumerate(np.linspace(0., 2.50, 81)):
        imagen = cuadro(textura, avance)
        mascara = anclaje.seguir_imagen(imagen)
        assert anclaje.localizado
        if i % 10 == 0:
            pose = odometria.estimar(anclaje.observacion)
            assert pose is not None
            nuevo = mapa.ampliar(anclaje.candidata, anclaje.matriz, pose)
            mascara = cv2.bitwise_or(nuevo, mascara)
            anclaje.incorporar_piso(mascara)
    np.testing.assert_allclose(pose.posicion, [2.50, 0., 1.20], atol=.20)
    assert mapa.cantidad >= len(originales) + 3
    assert max(m.centro[0] for m in marcas_del_mapa(mapa)) > extremo_inicial + 1.25
    for m, vertices in originales:
        np.testing.assert_array_equal(m.contorno, vertices)
    total = mapa.cantidad
    for _ in range(3):
        mapa.ampliar(anclaje.candidata, anclaje.matriz, pose)
    assert mapa.cantidad == total
    assert mapa.dibujar(imagen, mascara, anclaje.matriz)[1] > 0

    anclaje.interrumpir()
    for _ in range(4):
        anclaje.seguir_imagen(inicial)
    assert anclaje.localizado
    pose = odometria.estimar(anclaje.observacion)
    mascara = mapa.ampliar(anclaje.candidata, anclaje.matriz, pose)
    assert mapa.cantidad == total
    assert mapa.dibujar(inicial, mascara, anclaje.matriz)[1] >= len(originales)


def test_un_obstaculo_corta_la_extension_aunque_haya_piso_blanco_detras():
    proyector = PisoRGB(320, 240, 1.2, 30, 65)
    odometria = OdometriaVisual(proyector.plano, 1.2, 30)
    mapa = MapaMarcas(odometria.piso_desde_imagen, [])
    angulo = radians(30)
    rotacion = np.array([[0., -sin(angulo), cos(angulo)], [-1., 0., 0.],
                         [0., -cos(angulo), -sin(angulo)]])
    pose = PoseOptica(np.array([0., 0., 1.2]), rotacion)
    candidata = np.full((240, 320), 255, dtype=np.uint8)
    candidata[100:135] = 0
    observada = mapa.ampliar(candidata, np.eye(3), pose)
    assert mapa.cantidad > 0
    assert not observada[:135].any()
    assert all(m.centro[0] < 2.5 for m in marcas_del_mapa(mapa))
