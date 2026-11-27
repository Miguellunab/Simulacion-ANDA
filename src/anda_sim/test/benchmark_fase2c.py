"""Benchmark determinista y reproducible de ANDA Fase 2C frente a Codex Fase 2B.

Evalúa exactamente los mismos 18 escenarios sintéticos (con ruido estéreo Z^2, dropout,
reflejos, flying pixels, escalones bajos, patas de silla, puerta estrecha, rampa 10°,
césped normal y camuflado, laboratorio, mirada lateral 28°, deriva 6DoF y obstáculo móvil)
bajo las mismas entradas y métricas para:
  - Codex_Fase2B (`percepcion.segmentar` + `corredor.trazar`)
  - Fase2C_SinMemoria (`percepcion_2c.segmentar_2c` + `memoria.trazar_sin_memoria_2c`)
  - Fase2C_Memoria6DoF (`percepcion_2c.segmentar_2c` + `memoria.MemoriaEspacial6DoF`)

Uso dentro de ros-jazzy:
    python3 src/anda_sim/test/benchmark_fase2c.py
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
from math import cos, radians, sin, tan
from pathlib import Path
import time
from typing import Callable

import numpy as np

from anda_sim.corredor import Estilo, trazar as trazar_codex
from anda_sim.escena import CAMARA, ESQUINAS, impactos, pose_gafas
from anda_sim.evaluacion import muestras_huella
from anda_sim.geometria import CESPED, OBSTACULO, PARED, SUELO, rotar, xyz
from anda_sim.memoria import MemoriaEspacial6DoF, trazar_sin_memoria_2c
from anda_sim.mundos import (
    ALTURA_SUELO,
    CAJAS,
    CESPED_RGB,
    MADERA,
    MADERA_OSCURA,
    PARED_INTERIOR,
    PAVIMENTO,
    PORCELANA,
    altura_terreno,
    caja,
    pavimento,
    silla,
)
from anda_sim.percepcion import segmentar as segmentar_codex
from anda_sim.percepcion_2c import segmentar_2c
from anda_sim.rumbo import RumboEstimado


@dataclass
class FrameBenchmark:
    t: float
    origen_est: np.ndarray
    rotacion_est: np.ndarray
    origen_real: np.ndarray
    rotacion_real: np.ndarray
    frente_est: np.ndarray
    frente_real: np.ndarray
    puntos_mundo_est: np.ndarray
    puntos_cam: np.ndarray
    rgb: np.ndarray
    cajas_escena: tuple
    cajas_pequenas: tuple
    escenario_nombre: str
    z_suelo_fn: Callable
    transitable_fn: Callable
    exigir_cesped: bool = False
    usar_rumbo_estimado: bool = False
    perdida_seguimiento: bool = False


def _construir_escena_cajas(cajas):
    clases_c = np.array([c.clase for c in cajas], dtype=np.uint32)
    colores_c = np.array([c.color for c in cajas], dtype=np.uint8)
    bajos = np.array([c.minimo for c in cajas])
    altos = np.array([c.maximo for c in cajas])
    vertices = np.where(ESQUINAS, altos[:, None, :], bajos[:, None, :])
    return clases_c, colores_c, vertices


def _transitable_desde_cajas(xy, cajas, escenario='interior'):
    piso = cajas[0]
    val = ((xy >= piso.minimo[:2]) & (xy <= piso.maximo[:2])).all(axis=1)
    if escenario == 'exterior':
        val &= pavimento().contiene(xy)
    for c in cajas[1:]:
        if c.clase != SUELO and c.minimo[2] < ALTURA_SUELO + 1.85 and c.maximo[2] > ALTURA_SUELO - 0.01:
            val &= ~((xy >= c.minimo[:2]) & (xy <= c.maximo[:2])).all(axis=1)
    return val


def _en_cajas(xy, cajas_sub):
    if not cajas_sub:
        return np.zeros(len(xy), dtype=bool)
    hit = np.zeros(len(xy), dtype=bool)
    for c in cajas_sub:
        hit |= ((xy >= c.minimo[:2]) & (xy <= c.maximo[:2])).all(axis=1)
    return hit


def capturar_frame(
    cajas: tuple,
    x: float,
    y: float,
    altura: float,
    pitch: float,
    yaw: float,
    roll: float = 0.0,
    t: float = 0.0,
    rng: np.random.Generator | None = None,
    sigma_const_cm: float = 0.0,
    estereo_B_m: float = 0.0,
    estereo_f_px: float = 450.0,
    estereo_sigma_d: float = 0.0,
    dropout_pct: float = 0.0,
    reflejos_pct: float = 0.0,
    flying_pct: float = 0.0,
    cajas_pequenas: tuple = (),
    rampa_x0: float | None = None,
    rampa_deg: float = 0.0,
    escenario_nombre: str = 'interior',
    camuflaje_pct: float = 0.0,
    exigir_cesped: bool = False,
    usar_rumbo_estimado: bool = False,
    error_pose_xyz: tuple = (0.0, 0.0, 0.0),
    error_pose_pyr: tuple = (0.0, 0.0, 0.0),
    perdida_seguimiento: bool = False,
) -> FrameBenchmark:
    if rng is None:
        rng = np.random.default_rng(42)

    clases_c, colores_c, vertices = _construir_escena_cajas(cajas)
    rayos_opt = CAMARA.rayos()
    rayos_link = rayos_opt[:, [2, 0, 1]] * [1, -1, -1]
    pixeles_cam = np.arange(CAMARA.ancho * CAMARA.alto).reshape(CAMARA.alto, CAMARA.ancho)

    z_terreno = float(altura_terreno((x, y), cajas)) if any(
        i and c.clase == SUELO for i, c in enumerate(cajas)
    ) else ALTURA_SUELO
    pose_real = pose_gafas(x, y, altura + z_terreno - ALTURA_SUELO, pitch, yaw, roll)
    origen_real = xyz(pose_real.transform.translation)
    rot_real = rotar(np.eye(3), pose_real.transform.rotation)

    pose_est = pose_gafas(
        x + error_pose_xyz[0],
        y + error_pose_xyz[1],
        altura + z_terreno - ALTURA_SUELO + error_pose_xyz[2],
        pitch + error_pose_pyr[0],
        yaw + error_pose_pyr[1],
        roll + error_pose_pyr[2],
    )
    origen_est = xyz(pose_est.transform.translation)
    rot_est = rotar(np.eye(3), pose_est.transform.rotation)

    rayos_mundo = np.einsum('ij,jk->ik', rayos_link, rot_real)
    regiones = CAMARA.regiones(origen_real, rot_real, vertices, pixeles_cam)
    distancias, objetos = impactos(origen_real, rayos_mundo, cajas, regiones)

    if rampa_x0 is not None and rampa_deg > 0.0:
        slope = tan(radians(rampa_deg))
        n_r = np.array([-slope, 0.0, 1.0])
        d_r = ALTURA_SUELO - slope * rampa_x0
        denom = rayos_mundo @ n_r
        ok_r = np.abs(denom) > 1e-8
        t_r = np.full(len(rayos_mundo), np.inf)
        t_r[ok_r] = (d_r - origen_real @ n_r) / denom[ok_r]
        hit_p = origen_real + rayos_mundo * np.where(np.isfinite(t_r), t_r, 0.0)[:, None]
        valida_r = (
            ok_r & (t_r >= 0.15) & (t_r <= 9.0)
            & (hit_p[:, 0] >= rampa_x0) & (hit_p[:, 0] <= cajas[0].maximo[0])
            & (hit_p[:, 1] >= cajas[0].minimo[1]) & (hit_p[:, 1] <= cajas[0].maximo[1])
            & (t_r < distancias)
        )
        distancias[valida_r] = t_r[valida_r]
        objetos[valida_r] = 0

    validos_raw = objetos >= 0
    mundo_clean = origen_real + rayos_mundo[validos_raw] * distancias[validos_raw, None]
    obs_obj = objetos[validos_raw]
    clases = clases_c[obs_obj].copy()
    rgb = colores_c[obs_obj].copy()

    def z_suelo_fn(xy):
        xy = np.asarray(xy)
        if rampa_x0 is not None and rampa_deg > 0.0:
            return ALTURA_SUELO + np.maximum(0.0, xy[..., 0] - rampa_x0) * tan(radians(rampa_deg))
        if any(i and c.clase == SUELO for i, c in enumerate(cajas)):
            return altura_terreno(xy, cajas)
        return np.full(xy.shape[:-1], ALTURA_SUELO, dtype=float)

    z_ref = z_suelo_fn(mundo_clean[:, :2])
    superficie = (obs_obj == 0) & (np.abs(mundo_clean[:, 2] - z_ref) < 1e-3)
    for idx_c, c in enumerate(cajas[1:], start=1):
        if c.clase == SUELO:
            m = (obs_obj == idx_c) & np.isclose(mundo_clean[:, 2], c.altura(mundo_clean[:, 0]))
            superficie |= m
            clases[(obs_obj == idx_c) & ~m] = OBSTACULO
    clases[(obs_obj == 0) & ~superficie] = OBSTACULO

    if escenario_nombre == 'exterior':
        piso_mask = (obs_obj == 0) & superficie
        xy_p = mundo_clean[piso_mask, :2]
        en_pav = pavimento().contiene(xy_p)
        piso_idx = np.flatnonzero(piso_mask)
        clases[piso_idx[en_pav]] = SUELO
        rgb[piso_idx[en_pav]] = PAVIMENTO
        mezcla = camuflaje_pct / 100.0
        cesp = piso_idx[~en_pav]
        rgb[cesp] = np.round(rgb[cesp] * (1.0 - mezcla) + np.array(PAVIMENTO) * mezcla)

    pts_cam = rayos_opt[validos_raw] * distancias[validos_raw, None]
    keep = np.ones(len(pts_cam), dtype=bool)
    if dropout_pct > 0.0:
        keep &= rng.random(len(pts_cam)) >= (dropout_pct / 100.0)
    pts_cam = pts_cam[keep]
    clases = clases[keep]
    rgb = rgb[keep]

    if sigma_const_cm > 0.0 and len(pts_cam):
        dist = np.linalg.norm(pts_cam, axis=1)
        noise = rng.normal(0.0, sigma_const_cm / 100.0, len(dist))
        pts_cam = pts_cam * (np.maximum(0.10, dist + noise) / dist)[:, None]
    if estereo_B_m > 0.0 and estereo_sigma_d > 0.0 and len(pts_cam):
        z_opt = pts_cam[:, 2]
        sigma_z = (z_opt ** 2) / (estereo_f_px * estereo_B_m) * estereo_sigma_d
        z_noisy = np.maximum(0.15, z_opt + rng.normal(0.0, sigma_z))
        pts_cam = pts_cam * (z_noisy / z_opt)[:, None]

    # Reflejos y flying pixels en espacio óptico antes de proyectar por pose estimada.
    if reflejos_pct > 0.0 and len(pts_cam):
        suelo_idx = np.flatnonzero(clases == SUELO)
        n_ref = int(len(suelo_idx) * reflejos_pct / 100.0)
        if n_ref > 0:
            sel = rng.choice(suelo_idx, size=n_ref, replace=False)
            pts_cam[sel] *= rng.uniform(1.12, 1.35, n_ref)[:, None]
    if flying_pct > 0.0 and len(pts_cam):
        n_fly = int(len(pts_cam) * flying_pct / 100.0)
        if n_fly > 0:
            sel = rng.choice(len(pts_cam), size=n_fly, replace=False)
            pts_cam[sel] *= rng.uniform(0.35, 0.80, n_fly)[:, None]

    pts_link = pts_cam[:, [2, 0, 1]] * [1, -1, -1]
    pts_mundo_est = origen_est + pts_link @ rot_est

    frente_est = np.array([cos(radians(yaw + error_pose_pyr[1])),
                           sin(radians(yaw + error_pose_pyr[1])), 0.0])
    frente_real = np.array([cos(radians(yaw)), sin(radians(yaw)), 0.0])

    return FrameBenchmark(
        t=t,
        origen_est=origen_est,
        rotacion_est=rot_est,
        origen_real=origen_real,
        rotacion_real=rot_real,
        frente_est=frente_est,
        frente_real=frente_real,
        puntos_mundo_est=pts_mundo_est,
        puntos_cam=pts_cam,
        rgb=rgb,
        cajas_escena=cajas,
        cajas_pequenas=cajas_pequenas,
        escenario_nombre=escenario_nombre,
        z_suelo_fn=z_suelo_fn,
        transitable_fn=lambda xy: _transitable_desde_cajas(xy, cajas, escenario_nombre),
        exigir_cesped=exigir_cesped,
        usar_rumbo_estimado=usar_rumbo_estimado,
        perdida_seguimiento=perdida_seguimiento,
    )


def construir_escenarios() -> dict[str, list[FrameBenchmark]]:
    pasillo = (
        caja(-1.0, -1.4, 8.0, 1.4, -0.16, 0.0, PORCELANA, SUELO),
        caja(-1.0, 1.30, 8.0, 1.45, 0.0, 2.2, PARED_INTERIOR, PARED),
        caja(-1.0, -1.45, 8.0, -1.30, 0.0, 2.2, PARED_INTERIOR, PARED),
        caja(7.85, -1.45, 8.05, 1.45, 0.0, 2.2, PARED_INTERIOR, PARED),
    )
    esc = {}

    esc['S00_interior_canonico'] = [
        capturar_frame(CAJAS['interior'], 0.15, 0.0, 1.65, 32.0, 0.0,
                       rng=np.random.default_rng(100))
    ]
    esc['S01_pasillo_2_6m_limpio'] = [
        capturar_frame(pasillo, 0.0, 0.0, 1.65, 32.0, 0.0, rng=np.random.default_rng(101))
    ]
    esc['S02_estereo_moderado'] = [
        capturar_frame(pasillo, 0.0, 0.0, 1.65, 32.0, 0.0, rng=np.random.default_rng(200 + i),
                       estereo_B_m=0.10, estereo_sigma_d=0.50, dropout_pct=15.0)
        for i in range(5)
    ]
    esc['S03_estereo_severo_dropout'] = [
        capturar_frame(pasillo, 0.0, 0.0, 1.65, 32.0, 0.0, rng=np.random.default_rng(300 + i),
                       estereo_B_m=0.10, estereo_sigma_d=0.75, dropout_pct=55.0)
        for i in range(5)
    ]
    escalon_65 = caja(2.20, -1.30, 2.55, 1.30, 0.0, 0.065, PORCELANA, OBSTACULO)
    esc['S04_escalon_6_5cm_ruido'] = [
        capturar_frame((*pasillo, escalon_65), 0.0, 0.0, 1.65, 32.0, 0.0,
                       rng=np.random.default_rng(400 + i),
                       estereo_B_m=0.10, estereo_sigma_d=0.35, cajas_pequenas=(escalon_65,))
        for i in range(5)
    ]
    umbral_4 = caja(2.20, -1.30, 2.50, 1.30, 0.0, 0.042, PORCELANA, OBSTACULO)
    esc['S05_umbral_4_2cm_ruido'] = [
        capturar_frame((*pasillo, umbral_4), 0.0, 0.0, 1.65, 32.0, 0.0,
                       rng=np.random.default_rng(500 + i),
                       sigma_const_cm=1.2, cajas_pequenas=(umbral_4,))
        for i in range(5)
    ]
    obst_parcial = caja(2.05, -0.15, 2.85, 0.95, 0.0, 0.80, MADERA, OBSTACULO)
    esc['S06_obstaculo_parcial'] = [
        capturar_frame((*pasillo, obst_parcial), 0.0, 0.0, 1.65, 32.0, 0.0,
                       rng=np.random.default_rng(600 + i),
                       estereo_B_m=0.10, estereo_sigma_d=0.45, dropout_pct=15.0,
                       cajas_pequenas=(obst_parcial,))
        for i in range(5)
    ]
    caja_zap = caja(1.85, -0.10, 2.05, 0.10, 0.0, 0.12, MADERA_OSCURA, OBSTACULO)
    silla_obs = silla(2.75, 0.15, MADERA)
    esc['S07_patas_silla_y_caja'] = [
        capturar_frame((*pasillo, caja_zap, *silla_obs), 0.0, 0.0, 1.65, 32.0, 0.0,
                       rng=np.random.default_rng(700 + i),
                       estereo_B_m=0.10, estereo_sigma_d=0.30,
                       cajas_pequenas=(caja_zap, *silla_obs))
        for i in range(5)
    ]
    esc_puerta = (
        caja(-1.0, -1.4, 8.0, 1.4, -0.16, 0.0, PORCELANA, SUELO),
        caja(1.4, 0.36, 5.5, 1.40, 0.0, 2.2, PARED_INTERIOR, PARED),
        caja(1.4, -1.40, 5.5, -0.36, 0.0, 2.2, PARED_INTERIOR, PARED),
        caja(7.85, -1.45, 8.05, 1.45, 0.0, 2.2, PARED_INTERIOR, PARED),
    )
    esc['S08_puerta_estrecha_72cm'] = [
        capturar_frame(esc_puerta, 0.8, 0.0, 1.65, 32.0, 0.0,
                       rng=np.random.default_rng(800 + i),
                       estereo_B_m=0.10, estereo_sigma_d=0.40)
        for i in range(5)
    ]
    caja_real = caja(3.0, -0.25, 3.45, 0.25, 0.0, 0.35, MADERA, OBSTACULO)
    esc['S09_reflejos_y_flying_px'] = [
        capturar_frame((*pasillo, caja_real), 0.0, 0.0, 1.65, 32.0, 0.0,
                       rng=np.random.default_rng(900 + i),
                       estereo_B_m=0.10, estereo_sigma_d=0.35,
                       reflejos_pct=4.0, flying_pct=1.5, cajas_pequenas=(caja_real,))
        for i in range(5)
    ]
    esc['S10_rampa_10deg'] = [
        capturar_frame(pasillo, 0.0, 0.0, 1.65, 26.0, 0.0,
                       rng=np.random.default_rng(1000 + i),
                       estereo_B_m=0.10, estereo_sigma_d=0.30,
                       rampa_x0=2.0, rampa_deg=10.0)
        for i in range(3)
    ]
    mesa_ocl = caja(1.0, 0.15, 2.3, 1.30, 0.0, 0.80, MADERA, OBSTACULO)
    esc['S11_mesa_y_pitch_16deg'] = [
        capturar_frame((*pasillo, mesa_ocl), 0.0, 0.0, 1.65, 16.0, 0.0,
                       rng=np.random.default_rng(1100 + i),
                       estereo_B_m=0.10, estereo_sigma_d=0.35, cajas_pequenas=(mesa_ocl,))
        for i in range(5)
    ]
    obst_lat = caja(2.3, 0.25, 3.2, 1.25, 0.0, 0.80, MADERA, OBSTACULO)
    esc_final = caja(4.6, -1.30, 4.95, 1.30, 0.0, 0.065, PORCELANA, OBSTACULO)
    esc['S12_marcha_blackout_escalon'] = [
        capturar_frame(
            (*pasillo, obst_lat, esc_final), 0.08 * k, 0.0, 1.65,
            30.0 + 2.5 * sin(2 * np.pi * 1.4 * (k * 0.1)), 0.0,
            2.0 * cos(2 * np.pi * 0.7 * (k * 0.1)), t=k * 0.1,
            rng=np.random.default_rng(1200 + k),
            estereo_B_m=0.10, estereo_sigma_d=0.45,
            dropout_pct=88.0 if k in (7, 8) else 25.0,
            reflejos_pct=2.0, flying_pct=0.8, cajas_pequenas=(obst_lat, esc_final),
        )
        for k in range(20)
    ]
    esc['S13_parque_cesped_normal'] = [
        capturar_frame(CAJAS['exterior'], -0.11, -0.40, 1.65, 32.0, 9.8,
                       rng=np.random.default_rng(1300 + i),
                       estereo_B_m=0.10, estereo_sigma_d=0.30,
                       escenario_nombre='exterior', exigir_cesped=True)
        for i in range(3)
    ]
    esc['S14_cesped_camuflado_100'] = [
        capturar_frame(CAJAS['exterior'], -0.11, -0.40, 1.65, 32.0, -26.2,
                       rng=np.random.default_rng(1400 + i),
                       escenario_nombre='exterior', camuflaje_pct=100.0, exigir_cesped=True)
        for i in range(3)
    ]
    esc['S15_lab_mirada_lateral_28deg'] = [
        capturar_frame(
            CAJAS['laboratorio'], 0.45 + 0.095 * k, 0.0, 1.65, 32.0, 28.0, t=k * 0.1,
            rng=np.random.default_rng(1500 + k),
            estereo_B_m=0.10, estereo_sigma_d=0.30, dropout_pct=15.0,
            escenario_nombre='laboratorio',
            cajas_pequenas=(CAJAS['laboratorio'][-1],),
            usar_rumbo_estimado=True,
        )
        for k in range(24)
    ]
    esc['S16_estres_6dof_deriva_y_sesgos'] = [
        capturar_frame(
            (*pasillo, obst_parcial), 0.08 * k, 0.0, 1.65, 32.0, 0.0, t=k * 0.1,
            rng=np.random.default_rng(1600 + k),
            sigma_const_cm=2.0, dropout_pct=35.0,
            cajas_pequenas=(obst_parcial,),
            error_pose_xyz=(0.12 * (k * 0.1) - 0.015, 0.0, 0.0),
            error_pose_pyr=(2.0, 3.0, 2.0),
        )
        for k in range(20)
    ]
    # S17: Obstáculo móvil (frames 5..10) + apagón 6DoF (frames 13..15) + retorno suelo libre.
    caja_movil = caja(2.0, -0.45, 2.45, 0.45, 0.0, 0.45, MADERA, OBSTACULO)
    seq_movil = []
    for k in range(20):
        con_movil = 5 <= k <= 10
        apagon = 13 <= k <= 15
        c_esc = (*pasillo, caja_movil) if con_movil else pasillo
        seq_movil.append(
            capturar_frame(
                c_esc, 0.0, 0.0, 1.65, 32.0, 0.0, t=k * 0.1,
                rng=np.random.default_rng(1700 + k),
                estereo_B_m=0.10, estereo_sigma_d=0.35,
                cajas_pequenas=(caja_movil,) if con_movil else (),
                perdida_seguimiento=apagon,
            )
        )
    esc['S17_obstaculo_movil_y_apagon'] = seq_movil
    return esc


def _transformar_a_real(extremos, frame: FrameBenchmark):
    if not extremos:
        return []
    pts = np.asarray(extremos, dtype=float)
    local = (pts - frame.origen_est) @ frame.rotacion_est.T
    reales = local @ frame.rotacion_real + frame.origen_real
    return [tuple(p) for p in reales]


def evaluar_marcas(extremos: list, frame: FrameBenchmark, grosor: float = 0.067) -> dict:
    ext_reales = _transformar_a_real(extremos, frame)
    pares = list(zip(ext_reales[::2], ext_reales[1::2]))
    if not pares:
        return dict(n_marcas=0, huella_no_trans_pct=0.0, penetracion_peq_pct=0.0,
                    long_media_m=0.0, error_z_cm=None, tuvo_violacion=False)

    tot = no_tr = hit_peq = 0
    err_z_sq = []
    longs = []
    for a, b in pares:
        pa, pb = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
        longs.append(float(np.linalg.norm(pb[:2] - pa[:2])))
        huella = muestras_huella(np.array([pa, pb]), grosor)
        tot += len(huella)
        tr = frame.transitable_fn(huella[:, :2])
        no_tr += int(np.count_nonzero(~tr))
        if frame.cajas_pequenas:
            hit_peq += int(np.count_nonzero(_en_cajas(huella[:, :2], frame.cajas_pequenas)))
        z_gt = frame.z_suelo_fn(huella[:, :2])
        err_z_sq.extend((huella[:, 2] - z_gt) ** 2)

    return dict(
        n_marcas=len(pares),
        huella_no_trans_pct=round(100.0 * no_tr / max(1, tot), 2),
        penetracion_peq_pct=round(100.0 * hit_peq / max(1, tot), 2),
        long_media_m=round(float(np.mean(longs)), 3),
        error_z_cm=round(float(100.0 * np.sqrt(np.mean(err_z_sq))), 2) if err_z_sq else None,
        tuvo_violacion=(no_tr > 0),
    )


class CorredorCodex:
    nombre = 'Codex_Fase2B'

    def __init__(self):
        self.estilo = Estilo()
        self.reset()

    def reset(self):
        self.superficie = None
        self.rumbo = RumboEstimado()

    def procesar(self, frame: FrameBenchmark):
        if frame.perdida_seguimiento:
            self.reset()
            return []
        clases, plano = segmentar_codex(
            frame.puntos_mundo_est, frame.rgb, frame.origen_est,
            0.035, 12.0, True, self.superficie, 1.65, frame.exigir_cesped,
        )
        self.superficie = plano
        if plano is None or not np.any(clases == SUELO):
            return []
        frente = frame.frente_est
        if frame.usar_rumbo_estimado:
            frente, _ = self.rumbo.actualizar(frame.origen_est, frente, frame.t, [])
        return trazar_codex(frame.puntos_mundo_est, clases, frame.origen_est, frente,
                            self.estilo, plano)


class CorredorFase2CSinMemoria:
    nombre = 'Fase2C_SinMemoria'

    def __init__(self):
        self.estilo = Estilo()
        self.reset()

    def reset(self):
        self.superficie = None
        self.rumbo = RumboEstimado()

    def procesar(self, frame: FrameBenchmark):
        if frame.perdida_seguimiento:
            self.reset()
            return []
        clases, plano, diag = segmentar_2c(
            frame.puntos_mundo_est, frame.rgb, frame.origen_est,
            0.035, 12.0, True, self.superficie, 1.65, frame.exigir_cesped,
            puntos_cam=frame.puntos_cam,
        )
        self.superficie = plano
        if plano is None or not np.any(clases == SUELO):
            return []
        frente = frame.frente_est
        if frame.usar_rumbo_estimado:
            frente, _ = self.rumbo.actualizar(frame.origen_est, frente, frame.t, [])
        return trazar_sin_memoria_2c(
            frame.puntos_mundo_est, clases, frame.origen_est, frente,
            self.estilo, plano, horizonte=diag['horizonte_seguro'],
        )


class CorredorFase2CMemoria:
    nombre = 'Fase2C_Memoria6DoF'

    def __init__(self):
        self.estilo = Estilo()
        self.mem = MemoriaEspacial6DoF()
        self.reset()

    def reset(self):
        self.superficie = None
        self.mem.reset()
        self.rumbo = RumboEstimado()

    def procesar(self, frame: FrameBenchmark):
        if frame.perdida_seguimiento:
            self.reset()
            return []
        clases, plano, diag = segmentar_2c(
            frame.puntos_mundo_est, frame.rgb, frame.origen_est,
            0.035, 12.0, True, self.superficie, 1.65, frame.exigir_cesped,
            puntos_cam=frame.puntos_cam,
        )
        self.superficie = plano
        if plano is None or not np.any(clases == SUELO):
            self.mem.reset()
            return []
        self.mem.actualizar(frame.puntos_mundo_est, clases, frame.origen_est, frame.t,
                            plano, diag)
        frente = frame.frente_est
        if frame.usar_rumbo_estimado:
            frente, _ = self.rumbo.actualizar(frame.origen_est, frente, frame.t, [])
        return self.mem.trazar(
            frame.puntos_mundo_est, clases, frame.origen_est, frente,
            self.estilo, plano, horizonte=diag['horizonte_seguro'],
        )


def ejecutar_benchmark(salida: str | None = None):
    escenarios = construir_escenarios()
    algoritmos = [CorredorCodex(), CorredorFase2CSinMemoria(), CorredorFase2CMemoria()]
    secuencias = {
        'S12_marcha_blackout_escalon',
        'S15_lab_mirada_lateral_28deg',
        'S16_estres_6dof_deriva_y_sesgos',
        'S17_obstaculo_movil_y_apagon',
    }
    abstencion_esperada = {'S14_cesped_camuflado_100'}

    resultados = {alg.nombre: {} for alg in algoritmos}
    print('=' * 108)
    print(f'BENCHMARK DETERMINISTA FASE 2C ({len(algoritmos)} MOTORES x {len(escenarios)} ESCENARIOS)')
    print('=' * 108)

    for esc_nombre, frames in escenarios.items():
        es_seq = esc_nombre in secuencias
        print(f'\n--- {esc_nombre} ({len(frames)} frames, {"secuencia" if es_seq else "multi-semilla"}) ---')
        print(f'  {"Motor":22s} | {"Marcas":>6s} | {"ContSeg%":>8s} | {"NoTr%":>6s} | {"Peq%":>6s} | {"ErrZ(cm)":>8s} | {"ms":>6s}')
        print('  ' + '-' * 82)
        for alg in algoritmos:
            alg.reset()
            metricas = []
            tiempos = []
            for frame in frames:
                if not es_seq:
                    alg.reset()
                t0 = time.perf_counter()
                ext = alg.procesar(frame)
                tiempos.append((time.perf_counter() - t0) * 1000.0)
                metricas.append(evaluar_marcas(ext, frame))

            activos = [m for i, m in enumerate(metricas) if not frames[i].perdida_seguimiento]
            marcas_med = float(np.mean([m['n_marcas'] for m in activos]))
            if esc_nombre in abstencion_esperada:
                cont_pct = 100.0 * sum(1 for m in activos if m['n_marcas'] == 0) / len(activos)
            else:
                cont_pct = 100.0 * sum(
                    1 for m in activos if m['n_marcas'] >= 1 and not m['tuvo_violacion']
                ) / len(activos)
            con_m = [m for m in activos if m['n_marcas'] > 0]
            no_tr_med = float(np.mean([m['huella_no_trans_pct'] for m in con_m])) if con_m else 0.0
            no_tr_max = float(np.max([m['huella_no_trans_pct'] for m in con_m])) if con_m else 0.0
            peq_med = float(np.mean([m['penetracion_peq_pct'] for m in con_m])) if con_m else 0.0
            err_zs = [m['error_z_cm'] for m in con_m if m['error_z_cm'] is not None]
            err_z = float(np.mean(err_zs)) if err_zs else None
            ms_med = float(np.median(tiempos))

            resultados[alg.nombre][esc_nombre] = dict(
                marcas_med=round(marcas_med, 2),
                continuidad_segura_pct=round(cont_pct, 1),
                huella_no_trans_med_pct=round(no_tr_med, 2),
                huella_no_trans_max_pct=round(no_tr_max, 2),
                penetracion_peq_med_pct=round(peq_med, 2),
                error_z_cm=None if err_z is None else round(err_z, 2),
                tiempo_ms=round(ms_med, 2),
            )
            ez_s = f'{err_z:7.2f}' if err_z is not None else '    —  '
            print(f'  {alg.nombre:22s} | {marcas_med:6.2f} | {cont_pct:8.1f} | {no_tr_med:6.2f} | {peq_med:6.2f} | {ez_s:>8s} | {ms_med:6.2f}')

    if salida:
        out_path = Path(salida)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(json.dumps(resultados, indent=2, ensure_ascii=False))
        print(f'\nResultados guardados en: {out_path}')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--salida', default=None, help='Ruta JSON opcional para exportar resultados.')
    args = parser.parse_args()
    ejecutar_benchmark(args.salida)
