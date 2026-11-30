from itertools import count
from math import cos, radians, sin

import numpy as np
import rclpy
from sensor_msgs.msg import Image
from std_srvs.srv import Trigger

from anda_sim import camara
from anda_sim.odometria_visual import PoseOptica
from anda_sim.piso_rgb import dibujar
from anda_sim.radial import ConfiguracionRadial
from anda_sim.radial_camara import RadialCamara

from test_mapa_marcas import cuadro, plano


def test_la_camara_rgb_proyecta_guias_y_las_recorta_ante_una_oclusion(monkeypatch):
    reloj = count()
    monkeypatch.setattr(camara, 'monotonic', lambda: next(reloj) / 15)
    textura = plano()
    inicial = cuadro(textura, 0.)

    def recibir(nodo, imagen):
        alto, ancho = imagen.shape[:2]
        nodo.recibir(Image(width=ancho, height=alto, encoding='rgb8',
                           step=3 * ancho, data=imagen.tobytes()))

    rclpy.init()
    nodo = camara.Camara()
    try:
        assert nodo.geometria == 'radial'
        recibir(nodo, inicial)
        assert nodo.pose is None and nodo.cantidad == 0
        assert nodo.tomar_referencia(None, Trigger.Response()).success
        recibir(nodo, inicial)
        assert nodo.pose is not None and nodo.cantidad > 0
        centro = nodo.mapa.malla.centro
        pixeles = np.argwhere((nodo.marcada != inicial).any(axis=2))
        y, x = pixeles[len(pixeles) // 2]
        rueda = np.s_[y - 5:y + 6, x - 5:x + 6]
        ocupada = inicial.copy()
        ocupada[rueda] = 39
        recibir(nodo, ocupada)
        assert nodo.pose is not None and nodo.cantidad > 0
        np.testing.assert_array_equal(nodo.marcada[rueda], ocupada[rueda])

        perdida = np.full_like(inicial, (30, 70, 120))
        recibir(nodo, perdida)
        assert nodo.pose is None and nodo.cantidad == 0
        np.testing.assert_array_equal(nodo.marcada, perdida)
        for _ in range(5):
            recibir(nodo, inicial)
        assert nodo.pose is not None and nodo.cantidad > 0
        assert nodo.mapa.malla.centro == centro

        for avance in np.linspace(0., 0.75, 26):
            recibir(nodo, cuadro(textura, avance))
        assert nodo.pose is not None and nodo.cantidad > 0
        assert nodo.mapa.malla.centro == centro
        np.testing.assert_allclose(nodo.pose.posicion[0], 0.75, atol=0.2)
    finally:
        nodo.destroy_node()
        rclpy.shutdown()


def test_el_recentrado_en_avance_recto_conserva_la_fase():
    cfg = ConfiguracionRadial()
    radial = RadialCamara(np.eye(3), cfg, grosor=0.067, frecuencia=15,
                         suavizado_giro=0.18, suavizado_posicion=0, umbral_recentrado=2)
    radial.actualizar(PoseOptica(np.array([0., 0., 1.2]), np.eye(3)), (1., 0.), 0.)
    fases = np.array([c[:, 0].mean() for c in radial.contornos])
    radial.actualizar(PoseOptica(np.array([2.05, 0., 1.2]), np.eye(3)), (1., 0.), 0.1)
    assert radial.malla.centro == (1.92, 0, 0)
    nuevas = np.array([c[:, 0].mean() for c in radial.contornos])
    np.testing.assert_allclose(nuevas[:3], fases[3:])
    np.testing.assert_allclose(np.diff(nuevas), cfg.separacion_lineas)

    pasos = radians(45)
    radial.actualizar(PoseOptica(np.array([2.05, 0., 1.2]), np.eye(3)),
                      (cos(pasos), sin(pasos)), 0.2)
    assert 0 < radial.giro < pasos
    frente = np.array([cos(radial.giro), sin(radial.giro)])
    for contorno in radial.contornos:
        np.testing.assert_allclose((contorno[1] - contorno[0]) @ frente, 0, atol=1e-12)


def test_una_oclusion_divide_la_guia_y_se_conserva_el_tramo_principal():
    imagen = np.full((40, 100, 3), 160, dtype=np.uint8)
    piso = np.ones(imagen.shape[:2], dtype=bool)
    piso[:, 64:72] = False
    contorno = np.array([[15, 16], [84, 16], [84, 24], [15, 24]])
    marcada, cantidad = dibujar(imagen, piso, [contorno], segmento_unico=True)

    assert cantidad == 1 and np.any(marcada[:, :64] != imagen[:, :64])
    np.testing.assert_array_equal(marcada[:, 64:], imagen[:, 64:])
