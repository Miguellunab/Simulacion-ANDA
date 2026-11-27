"""Pruebas unitarias y de comportamiento para el Modo de Asistencia Básica V1."""

from math import cos, radians, sin
import time

import numpy as np

from anda_sim.ajustes import ANCLAJE
from anda_sim.basico_v1 import MotorBasicoV1, segmentar_v1
from anda_sim.escena import CAMARA, ESQUINAS, impactos, pose_gafas
from anda_sim.geometria import DESCONOCIDO, OBSTACULO, SUELO, rotar, xyz
from anda_sim.mundos import ALTURA_SUELO, CAJAS, MADERA, PARED_INTERIOR, PORCELANA, caja, silla
from anda_sim.percepcion_2c import segmentar_2c


AJUSTES = {n: a.defecto for n, a in ANCLAJE.items()}


def _capturar(cajas, x, y, pitch=32.0, yaw=0.0, roll=0.0, altura=1.65,
              dropout_pct=0.0, ruido_cm=0.0, rng=None, escenario='interior'):
    if rng is None:
        rng = np.random.default_rng(42)
    clases_c = np.array([c.clase for c in cajas], dtype=np.uint32)
    colores_c = np.array([c.color for c in cajas], dtype=np.uint8)
    bajos = np.array([c.minimo for c in cajas])
    altos = np.array([c.maximo for c in cajas])
    vertices = np.where(ESQUINAS, altos[:, None, :], bajos[:, None, :])

    rayos_opt = CAMARA.rayos()
    rayos_link = rayos_opt[:, [2, 0, 1]] * [1, -1, -1]
    pix = np.arange(CAMARA.ancho * CAMARA.alto).reshape(CAMARA.alto, CAMARA.ancho)

    pose = pose_gafas(x, y, altura, pitch, yaw, roll)
    origen = xyz(pose.transform.translation)
    rot = rotar(np.eye(3), pose.transform.rotation)
    rayos_m = np.einsum('ij,jk->ik', rayos_link, rot)
    reg = CAMARA.regiones(origen, rot, vertices, pix)
    dist, obj = impactos(origen, rayos_m, cajas, reg)

    validos = obj >= 0
    pts_cam = rayos_opt[validos] * dist[validos, None]
    if dropout_pct > 0.0:
        keep = rng.random(len(pts_cam)) >= (dropout_pct / 100.0)
        pts_cam = pts_cam[keep]
        obj_v = obj[validos][keep]
    else:
        obj_v = obj[validos]

    if ruido_cm > 0.0 and len(pts_cam):
        d = np.linalg.norm(pts_cam, axis=1)
        pts_cam = pts_cam * (np.maximum(0.1, d + rng.normal(0.0, ruido_cm / 100.0, len(d))) / d)[:, None]

    pts_link = pts_cam[:, [2, 0, 1]] * [1, -1, -1]
    mundo = origen + pts_link @ rot
    rgb = colores_c[obj_v].copy()
    frente = np.array([cos(radians(yaw)), sin(radians(yaw)), 0.0])
    return mundo, pts_cam, rgb, origen, frente


def _visibles_dict(motor, t):
    return {mid: (pts, alfa) for mid, pts, alfa in motor.visibles(t, 'anclado')}


def test_suelo_abierto_invarianza_y_continuidad():
    motor = MotorBasicoV1()
    cajas = (caja(-2.0, -4.0, 12.0, 4.0, -0.16, 0.0, PORCELANA, SUELO),)
    observadas_por_id = {}
    con_marcas = 0
    for k in range(32):
        t = k * 0.1
        x = 0.12 * k
        mundo, _, rgb, ori, fre = _capturar(cajas, x, 0.0)
        _, _, det = motor.procesar(
            mundo, rgb, ori, fre, t, 0.035, 12.0, 1.65, True, False, AJUSTES,
            presentacion_s=t,
        )
        assert det['valido']
        vis = _visibles_dict(motor, t + 0.15)
        if vis:
            con_marcas += 1
        for mid, (pts, _) in vis.items():
            if mid in observadas_por_id:
                np.testing.assert_allclose(pts, observadas_por_id[mid], atol=1e-6)
            else:
                observadas_por_id[mid] = pts

    assert con_marcas == 32
    # Las marcas nacidas a distancia media/lejana conservan los 3.2 m sin encogerse al acercarse.
    longs = [np.linalg.norm(np.asarray(pts[1][:2]) - np.asarray(pts[0][:2]))
             for pts in observadas_por_id.values()]
    assert max(longs) >= 3.15
    assert sum(1 for l in longs if l >= 3.0) >= len(longs) - 2


def test_oscilacion_cabeza_y_mirada_breve_sin_giros_ni_parpadeo():
    motor = MotorBasicoV1()
    cajas = (caja(-2.0, -4.0, 12.0, 4.0, -0.16, 0.0, PORCELANA, SUELO),)
    # Estabilizar inicialmente mirando al frente.
    for k in range(5):
        t = k * 0.1
        mundo, _, rgb, ori, fre = _capturar(cajas, 0.0, 0.0, yaw=0.0)
        motor.procesar(mundo, rgb, ori, fre, t, 0.035, 12.0, 1.65, True, False, AJUSTES, presentacion_s=t)
    ids_base = set(_visibles_dict(motor, 0.6))
    assert len(ids_base) >= 5

    # Oscilación natural de ±8° y mirada breve de 26° durante 140 ms (2 frames).
    yaws = [5.0, -6.0, 8.0, -7.0, 26.0, 26.0, 4.0, -3.0, 0.0]
    for idx, yaw in enumerate(yaws):
        t = 0.5 + idx * 0.07
        mundo, _, rgb, ori, fre = _capturar(cajas, 0.0, 0.0, yaw=yaw)
        _, _, det = motor.procesar(
            mundo, rgb, ori, fre, t, 0.035, 12.0, 1.65, True, False, AJUSTES, presentacion_s=t,
        )
        assert det.get('giros_confirmados', 0) == 0
        assert set(_visibles_dict(motor, t + 0.2)) == ids_base


def test_giro_intencional_responde_rapido_y_vuelve_al_frente():
    motor = MotorBasicoV1()
    cajas = (caja(-4.0, -6.0, 12.0, 6.0, -0.16, 0.0, PORCELANA, SUELO),)
    for k in range(4):
        t = k * 0.1
        mundo, _, rgb, ori, fre = _capturar(cajas, 0.0, 0.0, yaw=0.0)
        motor.procesar(mundo, rgb, ori, fre, t, 0.035, 12.0, 1.65, True, False, AJUSTES, presentacion_s=t)

    # Giro intencional de 45° sostenido durante 0.2 s.
    t_giro = None
    for k in range(6):
        t = 0.4 + k * 0.1
        mundo, _, rgb, ori, fre = _capturar(cajas, 0.0, 0.0, yaw=45.0)
        _, _, det = motor.procesar(
            mundo, rgb, ori, fre, t, 0.035, 12.0, 1.65, True, False, AJUSTES, presentacion_s=t,
        )
        if det.get('giros_confirmados', 0):
            t_giro = t - 0.4
            break
    assert t_giro is not None and t_giro <= 0.35
    assert abs(motor.anclaje.trayecto.rumbo - 45.0) < 2.0


def test_marcha_diagonal_y_retorno_al_frente_no_conserva_orientacion_vieja():
    motor = MotorBasicoV1()
    cajas = (caja(-4.0, -6.0, 14.0, 6.0, -0.16, 0.0, PORCELANA, SUELO),)
    # Usuario camina en diagonal (W+D => +X, -Y a 45°) mirando al frente (yaw=0°).
    for k in range(15):
        t = k * 0.1
        x, y = 0.08 * k, -0.08 * k
        mundo, _, rgb, ori, fre = _capturar(cajas, x, y, yaw=0.0)
        _, _, det = motor.procesar(
            mundo, rgb, ori, fre, t, 0.035, 12.0, 1.65, True, False, AJUSTES, presentacion_s=t,
        )
        # No debe torcer el rumbo a -45°.
        assert det['rumbo'] == 'mirada'
        assert abs(motor.anclaje.trayecto.rumbo) < 2.0

    # Ahora camina con ligera mirada lateral de 25° (debe seguir desplazamiento) y luego vuelve al frente.
    for k in range(15, 25):
        t = k * 0.1
        x = 0.08 * 15 + 0.12 * (k - 15)
        y = -0.08 * 15
        mundo, _, rgb, ori, fre = _capturar(cajas, x, y, yaw=25.0)
        motor.procesar(mundo, rgb, ori, fre, t, 0.035, 12.0, 1.65, True, False, AJUSTES, presentacion_s=t)

    # Se detiene y mira a yaw=0°: debe recuperar orientación frontal rápidamente.
    for k in range(25, 30):
        t = k * 0.1
        mundo, _, rgb, ori, fre = _capturar(cajas, x, y, yaw=0.0)
        motor.procesar(mundo, rgb, ori, fre, t, 0.035, 12.0, 1.65, True, False, AJUSTES, presentacion_s=t)
    assert abs(motor.anclaje.trayecto.rumbo) < 5.0


def test_paso_lateral_y_retroceso_sin_girar_90_ni_180():
    motor = MotorBasicoV1()
    cajas = (caja(-4.0, -6.0, 12.0, 6.0, -0.16, 0.0, PORCELANA, SUELO),)
    for k in range(5):
        t = k * 0.1
        mundo, _, rgb, ori, fre = _capturar(cajas, 2.0, 0.0, yaw=0.0)
        motor.procesar(mundo, rgb, ori, fre, t, 0.035, 12.0, 1.65, True, False, AJUSTES, presentacion_s=t)

    # Paso lateral puro en +Y (A) y retroceso en -X (S).
    for k in range(5, 14):
        t = k * 0.1
        y = 0.12 * (k - 4)
        mundo, _, rgb, ori, fre = _capturar(cajas, 2.0, y, yaw=0.0)
        _, _, det = motor.procesar(
            mundo, rgb, ori, fre, t, 0.035, 12.0, 1.65, True, False, AJUSTES, presentacion_s=t,
        )
        assert det['rumbo'] == 'mirada'
        assert abs(motor.anclaje.trayecto.rumbo) < 2.0

    for k in range(14, 22):
        t = k * 0.1
        x = 2.0 - 0.12 * (k - 13)
        mundo, _, rgb, ori, fre = _capturar(cajas, x, y, yaw=0.0)
        _, _, det = motor.procesar(
            mundo, rgb, ori, fre, t, 0.035, 12.0, 1.65, True, False, AJUSTES, presentacion_s=t,
        )
        assert det['rumbo'] == 'mirada'
        assert abs(motor.anclaje.trayecto.rumbo) < 2.0


def test_seguridad_obstaculos_escalon_silla_puerta_y_sin_parpadeo_en_borde():
    # 1) Interior con pared/obstáculo y sillas: ninguna marca invade cajas.
    motor = MotorBasicoV1()
    silla_obs = silla(2.3, 0.20, MADERA)
    cajas_obs = (
        caja(-1.0, -2.5, 8.0, 2.5, -0.16, 0.0, PORCELANA, SUELO),
        caja(3.0, -0.5, 3.5, 0.5, 0.0, 0.80, MADERA, OBSTACULO),
        *silla_obs,
    )
    rng = np.random.default_rng(7)
    for k in range(10):
        t = k * 0.1
        pitch = 32.0 + 1.0 * sin(k)
        yaw = 1.5 * cos(k)
        mundo, _, rgb, ori, fre = _capturar(cajas_obs, 0.0, 0.0, pitch=pitch, yaw=yaw, rng=rng)
        motor.procesar(mundo, rgb, ori, fre, t, 0.035, 12.0, 1.65, True, False, AJUSTES, presentacion_s=t)
        vis = _visibles_dict(motor, t + 0.15)
        for pts, _ in vis.values():
            p_arr = np.asarray(pts)
            # Ningún punto de la marca entra dentro del obstáculo central [3.0..3.5, -0.5..0.5].
            xs = np.linspace(p_arr[0, 0], p_arr[1, 0], 30)
            ys = np.linspace(p_arr[0, 1], p_arr[1, 1], 30)
            dentro_caja = (xs >= 3.0) & (xs <= 3.5) & (ys >= -0.5) & (ys <= 0.5)
            assert not np.any(dentro_caja)

    # 2) Escalón de 6.5 cm detiene el corredor antes de cruzarlo.
    motor_esc = MotorBasicoV1()
    cajas_esc = (
        caja(-1.0, -2.0, 8.0, 2.0, -0.16, 0.0, PORCELANA, SUELO),
        caja(2.30, -1.5, 2.60, 1.5, 0.0, 0.065, PORCELANA, OBSTACULO),
    )
    mundo, _, rgb, ori, fre = _capturar(cajas_esc, 0.0, 0.0)
    motor_esc.procesar(mundo, rgb, ori, fre, 0.0, 0.035, 12.0, 1.65, True, False, AJUSTES, presentacion_s=0.0)
    vis_esc = _visibles_dict(motor_esc, 0.2)
    assert vis_esc and max(max(p[0][0], p[1][0]) for p, _ in vis_esc.values()) < 2.30

    # 3) Puerta de 72 cm: deja pasar marcas estrechas sin tocar las paredes.
    motor_pta = MotorBasicoV1()
    cajas_pta = (
        caja(-1.0, -2.0, 8.0, 2.0, -0.16, 0.0, PORCELANA, SUELO),
        caja(2.0, 0.36, 4.5, 1.8, 0.0, 2.2, PARED_INTERIOR, OBSTACULO),
        caja(2.0, -1.8, 4.5, -0.36, 0.0, 2.2, PARED_INTERIOR, OBSTACULO),
    )
    mundo, _, rgb, ori, fre = _capturar(cajas_pta, 0.8, 0.0)
    motor_pta.procesar(mundo, rgb, ori, fre, 0.0, 0.035, 12.0, 1.65, True, False, AJUSTES, presentacion_s=0.0)
    vis_pta = _visibles_dict(motor_pta, 0.2)
    en_puerta = [pts for pts, _ in vis_pta.values() if 2.0 <= pts[0][0] <= 4.5]
    assert en_puerta
    for p0, p1 in en_puerta:
        assert -0.36 < p0[1] < p1[1] < 0.36


def test_perdida_seguimiento_sin_suelo_y_rendimiento_vs_fase2c():
    motor = MotorBasicoV1()
    mundo, pts_cam, rgb, ori, fre = _capturar(CAJAS['interior'], 0.15, 0.0)
    motor.procesar(mundo, rgb, ori, fre, 0.0, 0.035, 12.0, 1.65, True, False, AJUSTES, presentacion_s=0.0)
    assert len(_visibles_dict(motor, 0.2)) >= 5

    # Pérdida total de profundidad -> retirada inmediata en 0 ms.
    _, _, det_vacio = motor.procesar(
        np.empty((0, 3)), np.empty((0, 3), dtype=np.uint8),
        ori, fre, 0.1, 0.035, 12.0, 1.65, True, False, AJUSTES, presentacion_s=0.1,
    )
    assert not det_vacio['valido']
    assert len(_visibles_dict(motor, 0.1)) == 0

    # Rendimiento: Básico V1 (segmentación y pipeline completo) claramente más rápido que Fase 2C.
    from anda_sim.memoria import MemoriaEspacial6DoF
    t_v1 = []
    t_2c = []
    m_v1 = MotorBasicoV1()
    mem_2c = MemoriaEspacial6DoF()
    prev_2c = None
    for k in range(15):
        t0 = time.perf_counter()
        m_v1.procesar(mundo, rgb, ori, fre, k * 0.1, 0.035, 12.0, 1.65, True, False, AJUSTES, presentacion_s=k * 0.1)
        t_v1.append((time.perf_counter() - t0) * 1000.0)

        t0 = time.perf_counter()
        cls_2c, prev_2c, diag_2c = segmentar_2c(
            mundo, rgb, ori, 0.035, 12.0, True, prev_2c, 1.65, False, puntos_cam=pts_cam,
        )
        if prev_2c is not None:
            mem_2c.actualizar(mundo, cls_2c, ori, k * 0.1, prev_2c, diag_2c)
            mem_2c.trazar(mundo, cls_2c, ori, fre, m_v1.estilo, prev_2c,
                          horizonte=diag_2c['horizonte_seguro'])
        t_2c.append((time.perf_counter() - t0) * 1000.0)

    assert np.median(t_v1) < 0.75 * np.median(t_2c)
