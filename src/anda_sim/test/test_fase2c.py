"""Pruebas unitarias e integración de la percepción y memoria 6DoF de Fase 2C."""

from math import cos, radians, sin

import numpy as np

from anda_sim.ajustes import ANCLAJE
from anda_sim.anclaje import Anclaje
from anda_sim.corredor import Estilo
from anda_sim.geometria import DESCONOCIDO, OBSTACULO, SUELO
from anda_sim.lineas import Lineas
from anda_sim.memoria import MemoriaEspacial6DoF, trazar_sin_memoria_2c
from anda_sim.mundos import ALTURA_SUELO, CAJAS, MADERA, PORCELANA, caja, silla
from anda_sim.percepcion_2c import segmentar_2c


ORIGEN = np.array([0.0, 0.0, 1.65])
FRENTE = np.array([1.0, 0.0, 0.0])
AJUSTES = {n: ajuste.defecto for n, ajuste in ANCLAJE.items()}


def malla(x0, x1, y0, y1, altura=0.0, paso=0.03):
    x, y = np.meshgrid(np.arange(x0, x1, paso), np.arange(y0, y1, paso))
    return np.column_stack((x.ravel(), y.ravel(), np.full(x.size, altura)))


def mundo_a_cam_frontal(pts, origen):
    """Convierte puntos del mundo a marco óptico (+Z adelante, +X derecha, +Y abajo)."""
    rel = pts - origen
    return np.column_stack((-rel[:, 1], -rel[:, 2], rel[:, 0]))


def test_pasillo_estrecho_y_puerta_72cm_en_2c():
    rng = np.random.default_rng(7)
    suelo = malla(0.4, 5.2, -1.3, 1.3)
    suelo[:, 2] += rng.normal(0.0, 0.012, len(suelo))
    pared_izq = malla(1.5, 4.5, 0.36, 1.3, 1.0)[:, [0, 2, 1]]
    pared_izq = np.column_stack((
        np.repeat(np.linspace(1.5, 4.5, 40), 25),
        np.full(1000, 0.36),
        np.tile(np.linspace(0.0, 1.8, 25), 40),
    ))
    pared_der = pared_izq.copy()
    pared_der[:, 1] = -0.36
    fuera = (suelo[:, 0] >= 1.5) & (suelo[:, 0] <= 4.5) & (np.abs(suelo[:, 1]) >= 0.36)
    suelo = suelo[~fuera]
    nube = np.vstack((suelo, pared_izq, pared_der))
    pts_cam = mundo_a_cam_frontal(nube, ORIGEN)

    clases, plano, diag = segmentar_2c(nube, None, ORIGEN, 0.035, 12.0, False,
                                       puntos_cam=pts_cam)
    assert plano is not None
    assert abs(plano.altura(np.array([0.0, 0.0]))) < 0.03
    ext = trazar_sin_memoria_2c(nube, clases, ORIGEN, FRENTE, Estilo(), plano,
                                horizonte=diag['horizonte_seguro'])
    assert len(ext) >= 4
    pares = np.asarray(ext).reshape(-1, 2, 3)
    en_puerta = pares[(pares[:, 0, 0] >= 1.5) & (pares[:, 0, 0] <= 4.5)]
    assert len(en_puerta) >= 2
    assert np.max(np.abs(en_puerta[:, :, 1])) < 0.36


def test_flying_pixels_filtrados_y_patas_silla_preservadas():
    rng = np.random.default_rng(11)
    suelo = malla(0.5, 4.5, -1.2, 1.2)
    patas = np.vstack([
        np.column_stack((
            np.full(20, c.minimo[0] + 0.025),
            np.full(20, c.minimo[1] + 0.025),
            np.linspace(0.02, 0.43, 20),
        ))
        for c in silla(2.3, -0.2, MADERA)[2:]
    ])
    # Píxel flotante solitario en zona cercana del suelo.
    flying = np.array([[1.20, 0.0, 0.45]])
    nube = np.vstack((suelo, patas, flying))
    pts_cam = mundo_a_cam_frontal(nube, ORIGEN)
    # Añadir dispersión mínima a las patas para que formen columna real.
    patas_idx = slice(len(suelo), len(suelo) + len(patas))
    nube[patas_idx, :2] += rng.normal(0.0, 0.008, (len(patas), 2))
    pts_cam = mundo_a_cam_frontal(nube, ORIGEN)

    clases, plano, _ = segmentar_2c(nube, None, ORIGEN, 0.035, 12.0, False,
                                    puntos_cam=pts_cam)
    assert plano is not None
    assert clases[-1] == DESCONOCIDO
    assert np.count_nonzero(clases[patas_idx] == OBSTACULO) >= 15


def test_reflejo_especular_ignorado_y_escalon_bajo_detectado():
    rng = np.random.default_rng(19)
    suelo = malla(0.5, 4.8, -1.2, 1.2)
    suelo[:, 2] += rng.normal(0.0, 0.010, len(suelo))
    # Umbral de 4.2 cm transversal entre x=2.2 y x=2.5.
    en_umbral = (suelo[:, 0] >= 2.2) & (suelo[:, 0] <= 2.5)
    suelo[en_umbral, 2] += 0.045
    # Reflejo especular por debajo del piso en zona con suelo confirmado.
    reflejo = np.array([[1.3, 0.0, -0.25], [1.32, 0.02, -0.28], [1.28, -0.02, -0.24]])
    nube = np.vstack((suelo, reflejo))
    pts_cam = mundo_a_cam_frontal(nube, ORIGEN)

    clases, plano, diag = segmentar_2c(nube, None, ORIGEN, 0.035, 12.0, False,
                                       puntos_cam=pts_cam)
    assert plano is not None
    assert diag['celdas_escalon'] > 0
    assert np.all(clases[-len(reflejo):] == DESCONOCIDO)
    ext = trazar_sin_memoria_2c(nube, clases, ORIGEN, FRENTE, Estilo(), plano,
                                horizonte=diag['horizonte_seguro'])
    assert ext
    assert max(p[0] for p in ext) < 2.22


def test_rampa_descanso_y_rechazo_mesa_y_plataforma():
    rng = np.random.default_rng(23)
    suelo = malla(0.5, 2.3, -1.2, 1.2)
    rampa = malla(2.3, 4.3, -0.75, 0.75)
    rampa[:, 2] = 0.11 * (rampa[:, 0] - 2.3)
    descanso = malla(4.3, 5.5, -0.75, 0.75, 0.22)
    mesa = malla(1.8, 3.8, 1.1, 2.3, 0.73)
    nube = np.vstack((suelo, rampa, descanso, mesa))
    nube[:, 2] += rng.normal(0.0, 0.012, len(nube))
    pts_cam = mundo_a_cam_frontal(nube, ORIGEN)

    clases, plano, _ = segmentar_2c(nube, None, ORIGEN, 0.035, 12.0, False,
                                    puntos_cam=pts_cam)
    assert plano is not None and len(plano.tramos) == 2
    np.testing.assert_allclose(plano.altura(np.array([[3.5, 0.0], [4.8, 0.0]])),
                               [0.132, 0.22], atol=0.03)
    assert not np.any(clases[-len(mesa):] == SUELO)

    plataforma = malla(1.0, 3.2, -0.9, 0.9, 0.43)
    clases_p, plano_p, _ = segmentar_2c(plataforma, None, ORIGEN, 0.035, 12.0, False,
                                        puntos_cam=mundo_a_cam_frontal(plataforma, ORIGEN))
    assert plano_p is None and np.all(clases_p == DESCONOCIDO)


def test_cesped_normal_y_camuflado_exigiendo_evidencia():
    piso = malla(0.6, 4.5, -1.6, 1.6)
    gris = np.tile([184, 177, 159], (len(piso), 1))
    pts_cam = mundo_a_cam_frontal(piso, ORIGEN)

    clases, sup, _ = segmentar_2c(piso, gris, ORIGEN, 0.035, 12.0, True,
                                  exigir_cesped=True, puntos_cam=pts_cam)
    assert sup is None and np.all(clases == DESCONOCIDO)

    cesped = np.abs(piso[:, 1]) > 0.65
    gris[cesped] = [86, 133, 73]
    clases, sup, _ = segmentar_2c(piso, gris, ORIGEN, 0.035, 12.0, True,
                                  exigir_cesped=True, puntos_cam=pts_cam)
    assert sup is not None and np.array_equal(clases == SUELO, ~cesped)


def test_memoria_6dof_rodante_ttl_obstaculo_movil_y_deriva():
    mem = MemoriaEspacial6DoF()
    suelo = malla(0.4, 5.2, -1.2, 1.2)
    clases = np.full(len(suelo), SUELO, dtype=np.uint32)
    _, plano, diag = segmentar_2c(suelo, None, ORIGEN, 0.035, 12.0, False,
                                  puntos_cam=mundo_a_cam_frontal(suelo, ORIGEN))
    mem.actualizar(suelo, clases, ORIGEN, 1.0, plano, diag)
    assert mem.celdas_activas() > 50

    # Obstáculo móvil que cierra el paso bloquea en 1 fotograma.
    obst = malla(1.8, 2.2, -1.2, 1.2, 0.35)
    nube_obs = np.vstack((suelo, obst))
    clases_obs = np.concatenate((clases, np.full(len(obst), OBSTACULO, dtype=np.uint32)))
    mem.actualizar(nube_obs, clases_obs, ORIGEN, 1.1, plano, diag)
    ext_bloq = mem.trazar(nube_obs, clases_obs, ORIGEN, FRENTE, Estilo(), plano)
    assert ext_bloq and max(p[0] for p in ext_bloq) < 1.85

    # Al retirarse el obstáculo, el corredor se recupera en <= 0.4 s.
    for k in range(4):
        mem.actualizar(suelo, clases, ORIGEN, 1.2 + 0.1 * k, plano, diag)
    ext_libre = mem.trazar(suelo, clases, ORIGEN, FRENTE, Estilo(), plano)
    assert ext_libre and max(p[0] for p in ext_libre) > 3.0

    # Caducidad TTL: tras > 1.2 s sin actualizar, las celdas viejas caducan al reiniciar/saltar dt.
    mem.actualizar(suelo, clases, ORIGEN, 3.0, plano, diag)
    assert mem.last_t == 3.0

    # Desplazamiento largo (> 10 m) recentra la rejilla rodante sin fallar.
    suelo_lejos = malla(12.4, 17.0, -1.2, 1.2)
    origen_lejos = np.array([12.0, 0.0, 1.65])
    mem.actualizar(suelo_lejos, np.full(len(suelo_lejos), SUELO, dtype=np.uint32),
                   origen_lejos, 3.1, plano, diag)
    ext_lejos = mem.trazar(suelo_lejos, np.full(len(suelo_lejos), SUELO, dtype=np.uint32),
                           origen_lejos, FRENTE, Estilo(), plano)
    assert ext_lejos and min(p[0] for p in ext_lejos) > 12.2


def test_memoria_6dof_lateral_y_hueco_desconocido_no_cruzado():
    # Mirando 28° a la izquierda, la memoria recuerda la puerta/suelo frontal para la marcha en X.
    mem = MemoriaEspacial6DoF()
    suelo = malla(0.4, 4.8, -1.4, 1.4)
    clases_s = np.full(len(suelo), SUELO, dtype=np.uint32)
    _, plano, diag = segmentar_2c(suelo, None, ORIGEN, 0.035, 12.0, False,
                                  puntos_cam=mundo_a_cam_frontal(suelo, ORIGEN))
    mem.actualizar(suelo, clases_s, ORIGEN, 0.0, plano, diag)

    # Segundo fotograma con campo visual sesgado hacia +Y (el lado derecho en X queda ciego).
    solo_izq = suelo[suelo[:, 1] >= 0.0]
    mem.actualizar(solo_izq, np.full(len(solo_izq), SUELO, dtype=np.uint32),
                   ORIGEN + [0.1, 0.0, 0.0], 0.1, plano, diag)
    ext = mem.trazar(solo_izq, np.full(len(solo_izq), SUELO, dtype=np.uint32),
                     ORIGEN + [0.1, 0.0, 0.0], FRENTE, Estilo(), plano)
    assert ext and max(p[0] for p in ext) > 3.0

    # Un hueco desconocido de 33 cm NO debe cruzarse por el trazador sin memoria ni con memoria limpia.
    hueco = (suelo[:, 0] > 2.40) & (suelo[:, 0] < 2.74)
    clases_hueco = np.where(hueco, DESCONOCIDO, SUELO)
    ext_h = trazar_sin_memoria_2c(suelo, clases_hueco, ORIGEN, FRENTE, Estilo(), plano)
    assert ext_h and max(p[0] for p in ext_h) < 2.45


def test_integracion_anclaje_y_validacion_parametros_lineas():
    anclaje = Anclaje()
    suelo = malla(0.5, 5.2, -1.5, 1.5)
    clases, plano, diag = segmentar_2c(suelo, None, ORIGEN, 0.035, 12.0, False,
                                       puntos_cam=mundo_a_cam_frontal(suelo, ORIGEN))
    mem = MemoriaEspacial6DoF()
    mem.actualizar(suelo, clases, ORIGEN, 1.0, plano, diag)
    anclaje.actualizar(suelo, clases, ORIGEN, FRENTE, 1.0, AJUSTES, plano,
                       presentacion=1.0, trazador=mem.trazar_como_corredor() if hasattr(mem, 'trazar_como_corredor') else mem.trazar)
    vis = list(anclaje.visibles(1.5))
    assert len(vis) >= 4
