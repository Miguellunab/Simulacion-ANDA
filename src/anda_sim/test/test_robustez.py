from collections import deque
from types import SimpleNamespace

import numpy as np
from rclpy.time import Time

from anda_sim.ajustes import ANCLAJE
from anda_sim.anclaje import Anclaje, Marca, Trayecto
from anda_sim.corredor import Estilo, trazar
from anda_sim.escena import impactos, pose_gafas, pose_optica
from anda_sim.geometria import DESCONOCIDO, OBSTACULO, SUELO, rotar
from anda_sim.lineas import Lineas
from anda_sim.mundos import CAJAS
from anda_sim.percepcion import Plano, Superficie, segmentar
from anda_sim.rumbo import RumboEstimado


ORIGEN = np.array([0.0, 0.0, 1.65])
FRENTE = np.array([1.0, 0.0, 0.0])
PISO = Superficie(Plano(np.array([0.0, 0.0, 1.0]), np.zeros(3)))
AJUSTES = {n: ajuste.defecto for n, ajuste in ANCLAJE.items()}


def malla(x0, x1, y0, y1, altura=0.0, paso=0.028):
    x, y = np.meshgrid(np.arange(x0, x1, paso), np.arange(y0, y1, paso))
    return np.column_stack((x.ravel(), y.ravel(), np.full(x.size, altura)))


def test_aislados_no_vetan_el_corredor_y_un_obstaculo_de_7cm_si():
    rng = np.random.default_rng(42)
    suelo = malla(0.40, 5.01, -1.25, 1.25)
    xy = suelo[:, :2]
    huella = ((xy >= [1.76, -0.05]) & (xy <= [1.91, 0.13])).all(axis=1)
    suelo = suelo[~huella]
    suelo[:, 2] = rng.normal(0, 0.010, len(suelo))
    caja = malla(1.76, 1.91, -0.05, 0.13, 0.072, paso=0.015)
    aislados = np.array([[1.7, 0.6, 0.05], [2.1, -0.4, 0.05], [2.9, 0.0, 0.05]])
    nube = np.vstack((suelo, caja, aislados))
    clase, plano = segmentar(nube, None, ORIGEN, 0.035, 12, False)
    assert np.all(clase[-len(aislados):] == DESCONOCIDO)
    assert (clase[len(suelo):-len(aislados)] == OBSTACULO).mean() > 0.95
    extremos = np.asarray(trazar(nube, clase, ORIGEN, FRENTE,
                                Estilo(separacion=0.64), plano)).reshape(-1, 2, 3)
    assert len(extremos) >= 3 and extremos[-1, 0, 0] > 3
    cerca = extremos[abs(extremos[:, 0, 0] - 1.84) < 0.1]
    assert all(segmento[1, 1] < -0.05 or segmento[0, 1] > 0.13 for segmento in cerca)


def test_puerta_admite_un_trazo_estrecho_y_el_hueco_desconocido_no_se_cruza():
    suelo = malla(0.4, 4.9, -1.4, 1.4)
    puerta = ((suelo[:, 0] > 2.30) & (suelo[:, 0] < 2.64)) & (abs(suelo[:, 1]) >= 0.43)
    clase = np.where(puerta, OBSTACULO, SUELO)
    estilo = Estilo(separacion=0.64)
    marcas = np.asarray(trazar(suelo, clase, ORIGEN, FRENTE, estilo, PISO)).reshape(-1, 2, 3)
    paso = marcas[(marcas[:, 0, 0] >= 2.30) & (marcas[:, 0, 0] < 2.64)]
    assert len(paso) == 1 and np.max(abs(paso[:, :, 1])) < 0.43
    assert marcas[-1, 0, 0] > 3.8
    clase[(suelo[:, 0] > 3.1) & (suelo[:, 0] < 3.43)] = DESCONOCIDO
    truncadas = trazar(suelo, clase, ORIGEN, FRENTE, estilo, PISO)
    assert truncadas and max(m[0] for m in truncadas) < 3.43


def test_rampa_y_descanso_requieren_contacto_y_no_confirman_una_mesa():
    suelo = malla(0.50, 2.30, -1.25, 1.25)
    rampa = malla(2.30, 4.30, -0.75, 0.75)
    rampa[:, 2] = 0.11 * (rampa[:, 0] - 2.30)
    descanso = malla(4.30, 5.50, -0.75, 0.75, 0.22)
    mesa = malla(1.8, 3.8, 1.15, 2.35, 0.73)
    nube = np.vstack((suelo, rampa, descanso, mesa))
    clases, plano = segmentar(nube, None, ORIGEN, 0.035, 12, False)
    assert len(plano.tramos) == 2
    np.testing.assert_allclose(plano.altura(np.array([[3.6, 0.0], [4.7, 0.0]])),
                               [0.143, 0.22], atol=0.023)
    assert not np.any(clases[-len(mesa):] == SUELO)
    plataforma_aislada = malla(1.0, 3.2, -0.9, 0.9, 0.43)
    for anterior in (None, PISO):
        clases, plano = segmentar(plataforma_aislada, None, ORIGEN, 0.035, 12, False, anterior)
        assert plano is None and np.all(clases == DESCONOCIDO)


def test_bajo_incertidumbre_visual_se_puede_exigir_cesped_coplanar():
    plano = malla(0.6, 4.5, -1.6, 1.6)
    gris = np.tile([184, 177, 159], (len(plano), 1))
    clases, superficie = segmentar(plano, gris, ORIGEN, 0.035, 12, True, exigir_cesped=True)
    assert superficie is None and np.all(clases == DESCONOCIDO)
    cesped = abs(plano[:, 1]) > 0.65
    gris[cesped] = [86, 133, 73]
    clases, superficie = segmentar(plano, gris, ORIGEN, 0.035, 12, True, exigir_cesped=True)
    assert superficie is not None and np.array_equal(clases == SUELO, ~cesped)


def test_rumbo_sigue_desplazamiento_aunque_la_cabeza_mire_de_lado():
    estimador = RumboEstimado()
    lado = np.array([0.0, 1.0, 0.0])
    for i in range(5):
        rumbo, fuente = estimador.actualizar(ORIGEN + i * 0.10 * FRENTE, lado, i * 0.12, [])
    assert fuente == 'desplazamiento'
    np.testing.assert_allclose(rumbo, [1.0, 0.0])
    rumbo, fuente = estimador.actualizar(ORIGEN, lado, 2.0, [])
    assert fuente == 'mirada'
    np.testing.assert_allclose(rumbo, [0.0, 1.0])


def test_giro_no_cuenta_vacios_y_la_animacion_empieza_al_presentar():
    anclaje = Anclaje()
    suelo = malla(0.5, 5.4, -2.5, 2.5)
    clases = np.full(len(suelo), SUELO)
    anclaje.actualizar(suelo, clases, ORIGEN, FRENTE, 1.0, AJUSTES, presentacion=1.32)
    assert not list(anclaje.visibles(1.26))
    assert list(anclaje.visibles(1.70))
    assert not anclaje.confirmar_giro(35.0, 2.0, AJUSTES)
    assert not anclaje.confirmar_giro(35.0, 2.2, AJUSTES)
    assert not anclaje.confirmar_giro(35.0, 2.8, AJUSTES)
    assert not anclaje.confirmar_giro(35.0, 3.0, AJUSTES)
    assert anclaje.confirmar_giro(35.0, 3.21, AJUSTES)


def test_fundidos_publican_marcas_entrantes_y_salientes_en_el_mismo_instante():
    anclaje = Anclaje(Estilo(cantidad=2))
    antiguo, nuevo = [Trayecto(ORIGEN, rumbo, 0.0) for rumbo in (0, 30)]
    for trayecto, ids, inicio in ((antiguo, (1, 2), 0.0), (nuevo, (3, 4), 1.0)):
        for id_marca in ids:
            trayecto.marcas.append(Marca(id_marca, (), np.empty((0, 2)), id_marca, inicio, 0.3))
    anclaje.trayecto = antiguo
    anclaje.adoptar(nuevo, 1.0, AJUSTES)
    assert {i for i, _, _ in anclaje.visibles(1.2)} == {1, 2, 3, 4}
    assert {i for i, _, _ in anclaje.visibles(1.6)} == {3, 4}


def test_pose_optica_del_paquete_coincide_con_el_tf_del_eslabon():
    pose = pose_gafas(0.1, -0.3, 1.65, 32.7, 16.8, -3.2)
    optica = pose_optica(pose)
    esperado = rotar(np.eye(3)[:, [2, 0, 1]] * [1, -1, -1], pose.transform.rotation)
    np.testing.assert_allclose(rotar(np.eye(3), optica.transform.rotation), esperado)
    tiempo = Time(nanoseconds=100_000_000)
    nube = SimpleNamespace(header=SimpleNamespace(frame_id=optica.child_frame_id))
    nodo = SimpleNamespace(nubes_pendientes=deque([(tiempo, nube, False, tiempo)], maxlen=16),
                           poses_captura={(tiempo.nanoseconds, optica.child_frame_id):
                                          optica.transform},
                           vigencia_ns=350_000_000)
    captura = Lineas.tomar_captura(nodo, tiempo)
    assert captura[3] is optica.transform and nodo.fuente_pose == 'captura'


def test_el_rayo_de_profundidad_intersecta_la_pendiente_y_no_su_caja_envolvente():
    rampa = next(caja for caja in CAJAS['laboratorio'] if caja.pendiente)
    x = (rampa.minimo[0] + rampa.maximo[0]) / 2
    origen = np.array([x, 0.0, 3.0])
    distancia, objeto = impactos(origen, np.array([[0.0, 0.0, -1.0]]), [rampa], [slice(None)])
    assert objeto[0] == 0
    np.testing.assert_allclose(origen[2] - distancia[0], rampa.altura(x))
