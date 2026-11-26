from math import cos, radians, sin

import numpy as np

from anda_sim.ajustes import ANCLAJE
from anda_sim.anclaje import Anclaje
from anda_sim.geometria import OBSTACULO, SUELO


AJUSTES = {nombre: ajuste.defecto for nombre, ajuste in ANCLAJE.items()}


def observar(anclaje, segundos, x=0.0, giro=0.0, obstaculo=None):
    eje = np.arange(-6.0, 8.0, 0.06)
    a, b = np.meshgrid(eje, eje)
    suelo = np.column_stack([a.ravel(), b.ravel(), np.zeros(a.size)])
    suelo = suelo[suelo[:, 0] <= x + 4.4]
    clases = np.full(len(suelo), SUELO)
    if obstaculo is not None:
        suelo = np.vstack([suelo, obstaculo])
        clases = np.append(clases, np.full(len(obstaculo), OBSTACULO))
    angulo = radians(giro)
    anclaje.actualizar(suelo, clases, np.array([x, 0.0, 1.65]),
                       np.array([cos(angulo), sin(angulo), 0.0]), segundos, AJUSTES)


def marcas(anclaje, segundos):
    return {id_marca: (extremos, alfa) for id_marca, extremos, alfa in anclaje.visibles(segundos)}


def test_marcha_conserva_extremos_y_extiende_el_trayecto():
    anclaje = Anclaje()
    observar(anclaje, 0.0)
    inicio = marcas(anclaje, 0.7)
    observar(anclaje, 0.8, x=0.15, giro=9.0)
    assert marcas(anclaje, 0.8) == inicio
    observar(anclaje, 1.0, x=2.0)
    fin = marcas(anclaje, 1.7)

    assert inicio.keys() - fin.keys()
    assert inicio.keys() & fin.keys()
    assert fin.keys() - inicio.keys()
    for id_marca in inicio.keys() & fin.keys():
        assert fin[id_marca] == inicio[id_marca]
    assert all(extremos[0][0] > 2.0 for extremos, _ in fin.values())


def test_giro_breve_se_cancela_y_giro_sostenido_cruza_opacidades():
    anclaje = Anclaje()
    observar(anclaje, 0.0)
    originales = marcas(anclaje, 0.8)
    observar(anclaje, 0.8, giro=25.0)
    observar(anclaje, 0.95, giro=9.0)
    observar(anclaje, 1.05, giro=30.0)
    observar(anclaje, 1.39, giro=30.0)
    assert marcas(anclaje, 1.39) == originales
    observar(anclaje, 1.5, giro=30.0)
    durante = marcas(anclaje, 1.67)

    assert durante.keys() - originales.keys()
    assert durante.keys() & originales.keys()
    for id_marca in durante.keys() & originales.keys():
        assert durante[id_marca][0] == originales[id_marca][0]
    assert any(0 < durante[i][1] < 1 for i in durante.keys() & originales.keys())
    assert not marcas(anclaje, 2.3).keys() & originales.keys()


def test_obstaculo_entre_marcas_invalida_el_acceso_sin_desvanecer():
    anclaje = Anclaje()
    observar(anclaje, 0.0)
    inicio = marcas(anclaje, 0.7)
    primera, segunda = sorted(v[0][0][0] for v in inicio.values())[:2]
    muro = np.array([[(primera + segunda) / 2, y, 0.5] for y in np.arange(-3, 3, 0.05)])

    observar(anclaje, 0.8, obstaculo=muro)
    seguras = marcas(anclaje, 0.8)
    assert seguras
    assert all(extremos[0][0] <= primera for extremos, _ in seguras.values())
    assert all(inicio[i] == marca for i, marca in seguras.items())
