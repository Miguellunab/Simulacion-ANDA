from collections import deque
from types import SimpleNamespace

import numpy as np
from rclpy.time import Time
from tf2_ros import TransformException

from anda_sim.corredor import Estilo, trazar
from anda_sim.evaluacion import puntuar
from anda_sim.geometria import CESPED, DESCONOCIDO, OBSTACULO, PARED, SUELO
from anda_sim.lineas import Lineas
from anda_sim.percepcion import segmentar
from anda_sim.sensores import Sensores


def puntos_en_rectangulo(x, y, altura):
    xx, yy = np.meshgrid(x, y)
    return np.column_stack((xx.ravel(), yy.ravel(), np.full(xx.size, altura)))


def test_plano_con_pendiente_distingue_piso_cesped_escalon_y_pared():
    eje = np.linspace(-1.6, 1.6, 55)
    fondo = np.linspace(0.5, 4.5, 75)
    piso = puntos_en_rectangulo(fondo, eje, 0.0)
    piso[:, 2] = 0.04 * piso[:, 0]
    pared = puntos_en_rectangulo(np.linspace(0.5, 4.5, 100), np.linspace(0, 2, 100), 1.8)
    pared = pared[:, [0, 2, 1]]
    escalon = puntos_en_rectangulo(np.linspace(1, 1.2, 12), eje, 0.126)
    puntos = np.vstack((piso, pared, escalon))
    rgb = np.tile([195, 198, 190], (len(puntos), 1))
    cesped = piso[:, 1] < -0.8
    rgb[np.flatnonzero(cesped)] = [89, 132, 70]
    clases, plano = segmentar(puntos, rgb, np.array([0, 0, 1.65]), 0.035, 12, True)
    assert plano is not None
    np.testing.assert_array_equal(clases[:len(piso)] == SUELO, ~cesped)
    assert not np.any(clases[len(piso):] == SUELO)
    assert np.count_nonzero(clases[len(piso):] == OBSTACULO) > 100
    np.testing.assert_allclose(plano.altura(np.array([3.0, 0.0])), 0.12, atol=0.01)


def test_pared_y_plataforma_a_la_altura_de_las_gafas_no_confirman_suelo():
    eje = np.linspace(-1.6, 1.6, 45)
    pared = puntos_en_rectangulo(eje, eje + 1.6, 3.5)[:, [2, 0, 1]]
    plataforma = puntos_en_rectangulo(eje + 2.1, eje, 1.20)
    clases, plano = segmentar(np.vstack((pared, plataforma)), None, np.array([0, 0, 1.65]),
                              0.035, 12, False)
    assert plano is None
    assert np.all(clases == DESCONOCIDO)


def test_estilo_respeta_longitud_separacion_y_cantidad():
    puntos = puntos_en_rectangulo(np.arange(0.25, 5.1, 0.03), np.arange(-2, 2, 0.03), 0.0)
    extremos = np.array(trazar(puntos, np.full(len(puntos), SUELO), np.array([0, 0, 1.6]),
                               np.array([1, 0, 0]), Estilo(0.08, 0.9, 0.73, 3)))
    assert len(extremos) == 6
    np.testing.assert_allclose(np.diff(extremos[::2, 0]), 0.73)
    np.testing.assert_allclose(extremos[1::2, 1] - extremos[::2, 1], 0.9)


def test_metricas_distinguen_falsos_positivos_y_perdida_de_cobertura():
    resultado = puntuar(np.array([SUELO, CESPED, PARED, SUELO, SUELO]),
                        np.array([0, 1, 2, 3]), np.array([SUELO, SUELO, OBSTACULO, OBSTACULO]))
    assert resultado['precision'] == 0.5
    assert resultado['recall_observado'] == 0.5
    assert resultado['recall_total'] == 1 / 3
    assert resultado['fp_por_clase'] == {str(CESPED): 1, str(PARED): 0}


def test_sensor_reproducible_desfase_deriva_y_recuperacion():
    ajustes = dict(perdida_pct=40, ruido_cm=3, desfase_ms=100, deriva_cm_s=10,
                   error_pitch_deg=1, error_yaw_deg=2, error_roll_deg=3,
                   periodo_fallo_s=0.4, duracion_fallo_s=0.7)
    uno, dos = Sensores(42, 0), Sensores(42, 0)
    puntos = np.ones((80, 3))
    a, conserva = uno.degradar(puntos, ajustes)
    b, misma = dos.degradar(puntos, ajustes)
    np.testing.assert_array_equal(a, b)
    np.testing.assert_array_equal(conserva, misma)
    assert 0 < len(a) < len(puntos)
    uno.guardar_pose(0.0, [0, 0, 1.65, 32, 0, 0])
    uno.guardar_pose(0.2, [2, 0, 1.65, 32, 0, 0])
    estimada = uno.estimar(0.2, ajustes)
    np.testing.assert_allclose(estimada, [1.02, 0, 1.65, 33, 2, 3])
    assert uno.seguimiento(0.2, ajustes)
    assert not uno.seguimiento(0.5, ajustes)
    assert uno.seguimiento(1.15, ajustes)


def test_una_captura_sin_tf_no_impide_procesar_otra_reciente():
    reciente, anterior = Time(nanoseconds=190_000_000), Time(nanoseconds=160_000_000)
    ahora = Time(nanoseconds=200_000_000)
    nube = SimpleNamespace(header=SimpleNamespace(frame_id='optica'))
    transformacion = object()

    def buscar(_destino, _origen, sello):
        if sello == reciente:
            raise TransformException('El TF más reciente aún no llegó')
        return SimpleNamespace(transform=transformacion)

    pendientes = [(anterior, nube, False, anterior), (reciente, nube, False, reciente)]
    nodo = SimpleNamespace(nubes_pendientes=deque(pendientes, maxlen=16),
                           poses_captura={}, marcos_directos=set(),
                           tf=SimpleNamespace(lookup_transform=buscar), vigencia_ns=350_000_000)
    assert Lineas.tomar_captura(nodo, ahora) == (anterior, nube, False, transformacion, anterior)
    assert list(nodo.nubes_pendientes) == [pendientes[1]]
