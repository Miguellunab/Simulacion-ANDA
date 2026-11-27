"""Modo de asistencia básica V1: percepción rápida de suelo plano, corredor frontal estable y 6DoF ligero."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from math import atan2, cos, degrees, exp, floor, hypot, radians, sin

import numpy as np

from .corredor import Estilo, tramos
from .geometria import DESCONOCIDO, OBSTACULO, SUELO
from .percepcion import Plano, Superficie, indices_xy


CELDA_V1 = 0.16
FILAS_V1 = 38
COLS_V1 = 32
EJE_V1 = COLS_V1 // 2

TAM_MEM_V1 = 64
MARGEN_PASO_V1 = 0.08
ESCALON_V1 = 0.015
LONGITUD_MIN_MARCA = 0.28


def _suavizar(fraccion):
    t = max(0.0, min(1.0, fraccion))
    return t * t * (3.0 - 2.0 * t)


def _desplazar_2d(arr, dx, dy, valor_relleno):
    """Desplaza un arreglo 2D `dx, dy` celdas rellenando el borde nuevo."""
    h, w = arr.shape
    if abs(dx) >= h or abs(dy) >= w:
        arr.fill(valor_relleno)
        return
    sx_src = slice(max(0, dx), h + min(0, dx))
    sx_dst = slice(max(0, -dx), h - max(0, dx))
    sy_src = slice(max(0, dy), w + min(0, dy))
    sy_dst = slice(max(0, -dy), w - max(0, dy))
    nuevo = np.full_like(arr, valor_relleno)
    nuevo[sx_dst, sy_dst] = arr[sx_src, sy_src]
    arr[...] = nuevo


def _ejes_locales(frente):
    norma = hypot(float(frente[0]), float(frente[1]))
    if norma < 1e-6:
        return None, None
    avance = np.array([frente[0] / norma, frente[1] / norma], dtype=float)
    lateral = np.array([-avance[1], avance[0]], dtype=float)
    return avance, lateral


def _ajustar_huber_2it(pts_rel, r_xy, z0, inliers_init, tolerancia, pendiente,
                       origen, altura_camara, margen_altura):
    """Ajusta plano `z = a*x + b*y + c` con 2 iteraciones Huber-IRLS."""
    if np.count_nonzero(inliers_init) < 26:
        return None
    p_init = pts_rel[inliers_init]
    if np.linalg.eigvalsh(np.cov(p_init[:, :2].T))[0] < 0.004:
        return None

    w_dist = 1.0 / (1.0 + (r_xy / 2.0) ** 2)
    matriz = np.column_stack((pts_rel[:, 0], pts_rel[:, 1], np.ones(len(pts_rel))))
    y_z = pts_rel[:, 2]
    reg = np.diag([0.08, 0.12, 0.0])
    coef = np.array([0.0, 0.0, z0])
    corte_res = max(0.045, 1.45 * tolerancia)
    delta_huber = 0.015

    for it in range(2):
        res = y_z - matriz @ coef
        abs_r = np.abs(res)
        en_ventana = inliers_init if it == 0 else (abs_r <= corte_res)
        if it > 0 and np.count_nonzero(en_ventana) < 26:
            en_ventana = abs_r <= 0.080
        w_huber = np.where(abs_r <= delta_huber, 1.0, delta_huber / np.maximum(abs_r, 1e-6))
        w = np.where(en_ventana, w_dist * w_huber, 0.0)
        mw = matriz * w[:, None]
        try:
            coef = np.linalg.solve(mw.T @ matriz + reg, mw.T @ y_z)
        except np.linalg.LinAlgError:
            break

    a, b, c = coef
    normal = np.array([-a, -b, 1.0])
    normal /= np.linalg.norm(normal)
    vertical = cos(radians(pendiente))
    if normal[2] < vertical:
        inliers_horiz = pts_rel[np.abs(pts_rel[:, 2] - z0) <= max(0.055, tolerancia * 1.5)]
        if len(inliers_horiz) < 26 or np.linalg.eigvalsh(np.cov(inliers_horiz[:, :2].T))[0] < 0.004:
            return None
        normal = np.array([0.0, 0.0, 1.0])
        c = float(np.median(inliers_horiz[:, 2]))

    holgura = -float(c)
    if abs(holgura - altura_camara) >= margen_altura:
        return None
    plano = Plano(normal, np.array([origen[0], origen[1], origen[2] + c]))
    margen_final = max(0.055, tolerancia * 1.5)
    if np.count_nonzero(np.abs(plano.distancia(pts_rel + origen)) <= margen_final) < 26:
        return None
    return plano


def ajustar_plano_v1(puntos, origen, tolerancia, pendiente, altura_camara=1.65, anterior=None,
                     margen_altura=0.36, frame_idx=0):
    """Estima el plano del suelo plano con bloqueo temporal y fallback por histograma 1D."""
    n = len(puntos)
    if n < 30:
        return None

    step = max(1, n // 1200)
    pts_sub = puntos[::step]
    rel = pts_sub - origen
    r_xy = np.hypot(rel[:, 0], rel[:, 1])
    banda_z = margen_altura + 0.14
    en_banda = (np.abs(-rel[:, 2] - altura_camara) <= banda_z) & (r_xy <= 6.2)
    n_banda = int(np.count_nonzero(en_banda))
    if n_banda < 26:
        return None

    pts_b = rel[en_banda]
    r_b = r_xy[en_banda]

    if anterior is not None:
        pts_world_b = pts_b + origen
        res_prev = anterior.distancia(pts_world_b)
        tol_lock = max(0.045, tolerancia * 1.35)
        inliers = np.abs(res_prev) <= tol_lock
        n_in = int(np.count_nonzero(inliers))
        if n_in >= 50 and n_in >= 0.25 * n_banda:
            med_abs = float(np.median(np.abs(res_prev[inliers])))
            if frame_idx % 5 != 0 and med_abs <= 0.015:
                dz = float(np.median(res_prev[inliers])) / max(0.5, float(anterior.normal[2]))
                z_new = float(anterior.altura(origen[:2])) + 0.35 * dz
                if abs((origen[2] - z_new) - altura_camara) < margen_altura:
                    return Plano(anterior.normal, np.array([origen[0], origen[1], z_new]))
            z_init = float(anterior.altura(origen[:2]) - origen[2])
            actual = _ajustar_huber_2it(
                pts_b, r_b, z_init, inliers, tolerancia, pendiente,
                origen, altura_camara, margen_altura,
            )
            if actual is not None:
                return _estabilizar_plano_v1(actual, anterior, origen)

    # Arranque en frío o recuperación tras pérdida de bloqueo: histograma 1D guiado por gravedad.
    cercanos = r_b <= 2.8
    pts_init = pts_b[cercanos] if np.count_nonzero(cercanos) >= 40 else pts_b
    r_init = r_b[cercanos] if np.count_nonzero(cercanos) >= 40 else r_b
    pesos_init = 1.0 / (1.0 + (r_init / 1.8) ** 2)

    z_min = -(altura_camara + banda_z)
    z_max = -(altura_camara - banda_z)
    edges = np.arange(z_min - 0.012, z_max + 0.030, 0.025)
    if len(edges) < 4:
        return None
    hist, _ = np.histogram(pts_init[:, 2], bins=edges, weights=pesos_init)
    hist_s = np.convolve(hist, [0.25, 0.5, 0.25], mode='same')
    if float(hist_s.max()) <= 1e-8:
        return None

    centros = 0.5 * (edges[:-1] + edges[1:])
    if anterior is not None:
        z_prior = float(anterior.altura(origen[:2]) - origen[2])
        score = hist_s * (1.0 + 0.65 * np.exp(-0.5 * ((centros - z_prior) / 0.12) ** 2))
    else:
        score = hist_s

    plausibles = np.abs(-centros - altura_camara) <= (margen_altura + 0.05)
    picos = np.flatnonzero(plausibles & (score >= 0.22 * float(score.max())))
    if not len(picos):
        return None
    idx_pico = int(picos[0])
    lo = max(0, idx_pico - 1)
    hi = min(len(score), idx_pico + 4)
    ventana = np.where(plausibles[lo:hi], score[lo:hi], -1.0)
    z0 = float(centros[lo + int(np.argmax(ventana))])

    inliers = np.abs(pts_b[:, 2] - z0) <= max(0.042, tolerancia * 1.2)
    if np.count_nonzero(inliers) < 26:
        inliers = np.abs(pts_b[:, 2] - z0) <= 0.075
    actual = _ajustar_huber_2it(
        pts_b, r_b, z0, inliers, tolerancia, pendiente,
        origen, altura_camara, margen_altura,
    )
    if actual is None:
        return None
    return _estabilizar_plano_v1(actual, anterior, origen)


def _estabilizar_plano_v1(actual, anterior, origen):
    if anterior is None:
        return actual
    xy = origen[:2]
    ultima = float(anterior.altura(xy))
    nueva = float(actual.altura(xy))
    if abs(ultima - nueva) > 0.06 or float(actual.normal @ anterior.normal) < cos(radians(5.0)):
        return actual
    normal = 0.70 * anterior.normal + 0.30 * actual.normal
    normal /= np.linalg.norm(normal)
    return Plano(normal, np.r_[xy, 0.70 * ultima + 0.30 * nueva])


def _estimar_sigma_v1(residuo, tolerancia):
    step = max(1, len(residuo) // 800)
    sub = residuo[::step]
    neg = sub[(sub >= -0.14) & (sub < 0.0)]
    if len(neg) >= 30:
        mad = 1.4826 * float(np.median(np.abs(neg)))
        return float(np.clip(mad, 0.008, 0.050))
    banda = sub[(sub >= -0.14) & (sub <= 0.045)]
    if len(banda) >= 20:
        mad = 1.4826 * float(np.median(np.abs(banda)))
        return float(np.clip(mad, 0.008, 0.050))
    return float(np.clip(tolerancia * 0.25, 0.008, 0.050))


def segmentar_v1(puntos, rgb, origen, tolerancia, pendiente, filtro_verde, anterior=None,
                 altura_camara=1.65, exigir_cesped=False, frame_idx=0):
    """Segmenta suelo plano y obstáculos confirmados en celdas de 16 cm."""
    clases = np.full(len(puntos), DESCONOCIDO, dtype=np.uint32)
    diag = {
        'sigma_est': max(0.008, tolerancia * 0.25),
        'horizonte_seguro': 5.2,
        'exigir_cesped_fallo': False,
    }
    if len(puntos) < 30:
        return clases, None, diag

    previa = anterior.base if anterior is not None else None
    base = ajustar_plano_v1(
        puntos, origen, tolerancia, pendiente, altura_camara, previa, frame_idx=frame_idx,
    )
    if base is None:
        return clases, None, diag

    superficie = Superficie(base, ())
    n_xy = base.normal[:2] / base.normal[2]
    d_base = float(base.punto[2] + base.punto[:2] @ n_xy)
    res = puntos[:, 2] + (puntos[:, :2] @ n_xy) - d_base
    sigma_est = _estimar_sigma_v1(res, tolerancia)
    diag['sigma_est'] = sigma_est
    diag['horizonte_seguro'] = float(np.clip(5.4 - max(0.0, sigma_est - 0.025) * 45.0, 3.6, 5.4))

    r_xy = np.hypot(puntos[:, 0] - origen[0], puntos[:, 1] - origen[1])
    tol_suelo = np.minimum(0.068, np.maximum(tolerancia * (0.75 + 0.10 * r_xy), 2.1 * sigma_est))

    verde = np.zeros(len(puntos), dtype=bool)
    if (filtro_verde or exigir_cesped) and rgb is not None:
        g16 = rgb[:, 1].astype(np.int16)
        rb_max = np.maximum(rgb[:, 0], rgb[:, 2]).astype(np.int16)
        verde = (10 * (g16 - rb_max)) > np.maximum(140, g16)

    en_plano = np.abs(res) <= tol_suelo
    if exigir_cesped and np.count_nonzero(en_plano & verde) < 40:
        clases[verde] = OBSTACULO
        diag['exigir_cesped_fallo'] = True
        return clases, None, diag

    suelo = en_plano & ~verde
    cand_sobre = (res > np.maximum(0.042, tol_suelo * 1.15)) & (res <= 2.05) & ~verde
    cand_bajo = (res < -np.maximum(0.080, 2.6 * sigma_est)) & (res >= -1.2) & ~verde

    if cand_sobre.any() or cand_bajo.any():
        celdas = np.floor((puntos[:, :2] - origen[:2]) * (1.0 / CELDA_V1)).astype(np.int32)
        celdas -= celdas.min(axis=0)
        ix, iy = celdas[:, 0], celdas[:, 1]
        inversos = ix + (int(ix.max()) + 1) * iy
        n_cels = int(inversos.max()) + 1
        libres_cel = np.bincount(inversos[suelo], minlength=n_cels)
        votos_sobre = np.bincount(inversos[cand_sobre], minlength=n_cels)
        altos_cel = np.bincount(inversos[cand_sobre & (res >= 0.11)], minlength=n_cels)
        votos_bajo = np.bincount(inversos[cand_bajo], minlength=n_cels)

        # Escalón bajo coherente en celdas de 16 cm.
        baja_banda = (~verde) & (res >= -0.08) & (res <= 0.25)
        cnt_low = np.bincount(inversos[baja_banda], minlength=n_cels)
        sum_h = np.bincount(inversos[baja_banda], weights=res[baja_banda], minlength=n_cels)
        mean_res = np.divide(sum_h, cnt_low, out=np.zeros(n_cels), where=cnt_low > 0)
        se_mean = sigma_est / np.sqrt(np.maximum(1, cnt_low))
        celda_escalon = (cnt_low >= 5) & (mean_res > np.maximum(0.036, 2.5 * se_mean))

        celda_foso = (votos_bajo >= 3) & (libres_cel < 2)
        celda_ocupada = (
            ((votos_sobre >= 3) & (votos_sobre >= 0.25 * libres_cel))
            | (altos_cel >= 3)
            | celda_escalon
            | celda_foso
        )

        es_obst = (
            (cand_sobre & celda_ocupada[inversos])
            | (celda_escalon[inversos] & (res > 0.024) & ~verde)
            | (cand_bajo & celda_foso[inversos])
        )
        suelo &= ~((altos_cel >= 3)[inversos])
        suelo &= ~(celda_escalon[inversos] & (res > 0.024))
        clases[es_obst] = OBSTACULO

    clases[suelo] = SUELO
    clases[verde] = OBSTACULO
    return clases, superficie, diag


class MemoriaLigeraV1:
    """Memoria espacial rodante ligera (64x64 celdas de 16 cm) en `odom`."""

    def __init__(self, res=CELDA_V1, tamano=TAM_MEM_V1):
        self.res = res
        self.tamano = tamano
        self._rr = (np.arange(FILAS_V1) + 0.5) * res
        self._cc = (np.arange(COLS_V1) - EJE_V1 + 0.5) * res
        self._r_g, self._c_g = np.meshgrid(self._rr, self._cc, indexing='ij')
        self.reset()

    def reset(self):
        n = self.tamano
        self.ox_idx = None
        self.oy_idx = None
        self.log_odds = np.zeros((n, n), dtype=np.float32)
        self.hits = np.zeros((n, n), dtype=np.float32)
        self.last_free_t = np.full((n, n), -1e9, dtype=np.float64)
        self.last_occ_t = np.full((n, n), -1e9, dtype=np.float64)
        self.last_t = None
        self.last_origen = None
        self.last_z_suelo = None

    def _recentrar(self, origen):
        nuevo_ox = floor(origen[0] / self.res) - self.tamano // 2
        nuevo_oy = floor(origen[1] / self.res) - self.tamano // 2
        if self.ox_idx is None:
            self.ox_idx, self.oy_idx = nuevo_ox, nuevo_oy
            return
        dx = nuevo_ox - self.ox_idx
        dy = nuevo_oy - self.oy_idx
        if dx == 0 and dy == 0:
            return
        for arr, val in (
            (self.log_odds, 0.0),
            (self.hits, 0.0),
            (self.last_free_t, -1e9),
            (self.last_occ_t, -1e9),
        ):
            _desplazar_2d(arr, dx, dy, val)
        self.ox_idx, self.oy_idx = nuevo_ox, nuevo_oy

    def celdas_activas(self):
        return int(np.count_nonzero(self.hits >= 0.4))

    def actualizar(self, puntos, clases, origen, sello, superficie):
        if superficie is None or np.count_nonzero(clases == SUELO) < 12:
            return
        if self.last_t is not None:
            dt = sello - self.last_t
            if dt < 0.0 or dt > 0.45:
                self.reset()
                dt = 0.1
        else:
            dt = 0.1
        if self.last_origen is not None:
            ds = hypot(float(origen[0] - self.last_origen[0]),
                       float(origen[1] - self.last_origen[1]))
            if ds > 0.85:
                self.reset()
                ds = 0.0
        else:
            ds = 0.0

        self._recentrar(origen)

        decay_free = exp(-dt / 0.70) * exp(-ds / 2.0)
        decay_occ = exp(-dt / 0.55) * exp(-ds / 2.0)
        es_free = self.log_odds < 0.0
        self.log_odds[es_free] *= decay_free
        self.log_odds[~es_free] *= decay_occ
        self.hits *= exp(-dt / 0.80)

        exp_free = (self.log_odds < 0.0) & ((sello - self.last_free_t) > 0.85)
        exp_occ = (self.log_odds > 0.0) & ((sello - self.last_occ_t) > 0.65)
        self.log_odds[exp_free | exp_occ] = 0.0
        self.hits[exp_free | exp_occ] = 0.0

        ix = np.floor(puntos[:, 0] * (1.0 / self.res)).astype(np.int32) - self.ox_idx
        iy = np.floor(puntos[:, 1] * (1.0 / self.res)).astype(np.int32) - self.oy_idx
        dentro = (ix >= 0) & (ix < self.tamano) & (iy >= 0) & (iy < self.tamano)
        flat = ix * self.tamano + iy
        n2 = self.tamano * self.tamano

        suelo = dentro & (clases == SUELO)
        obst = dentro & (clases != SUELO) & (clases != DESCONOCIDO)
        c_ok = np.bincount(flat[suelo], minlength=n2).reshape(self.tamano, self.tamano)
        c_bad = np.bincount(flat[obst], minlength=n2).reshape(self.tamano, self.tamano)

        tot = c_ok + c_bad
        frac_bad = c_bad / np.maximum(1, tot)
        occ_hit = ((c_bad >= 3) & (frac_bad >= 0.18)) | (c_bad >= 5)
        free_hit = (c_ok >= 2) & ~occ_hit

        z_suelo = float(superficie.altura(origen[:2]))
        salto = self.last_z_suelo is not None and abs(z_suelo - self.last_z_suelo) > 0.06
        activas_prev = self.hits >= 0.4
        solape = int(np.count_nonzero((occ_hit | free_hit) & activas_prev))
        conflictos = int(np.count_nonzero(
            (occ_hit & (self.log_odds < -0.5)) | (free_hit & (self.log_odds > 0.5))
        ))
        if salto or (solape >= 8 and conflictos / solape > 0.20):
            self.log_odds *= 0.20
            self.hits *= 0.35

        despeje = free_hit & (c_ok >= 4) & (c_bad == 0) & (self.log_odds > 0.0)
        self.log_odds[despeje] = np.maximum(-2.0, self.log_odds[despeje] - 1.8)
        libre_puro = free_hit & ~despeje
        self.log_odds[libre_puro] = np.maximum(-2.2, self.log_odds[libre_puro] - 0.95)
        self.last_free_t[free_hit] = sello

        self.log_odds[occ_hit] = np.minimum(3.0, np.maximum(1.5, self.log_odds[occ_hit] + 2.4))
        self.last_occ_t[occ_hit] = sello
        self.hits[occ_hit | free_hit] = np.minimum(6.0, self.hits[occ_hit | free_hit] + 1.0)

        self.last_t = sello
        self.last_origen = origen[:2].copy()
        self.last_z_suelo = z_suelo

    def muestrear_rejilla(self, base_xy, avance, lateral):
        """Muestrea memoria en la rejilla local alineada con `base_xy`."""
        wx = base_xy[0] + self._r_g * avance[0] + self._c_g * lateral[0]
        wy = base_xy[1] + self._r_g * avance[1] + self._c_g * lateral[1]
        mix = np.floor(wx / self.res).astype(np.int32) - self.ox_idx
        miy = np.floor(wy / self.res).astype(np.int32) - self.oy_idx
        valido = (mix >= 0) & (mix < self.tamano) & (miy >= 0) & (miy < self.tamano)

        lo = np.zeros((FILAS_V1, COLS_V1), dtype=np.float32)
        hi = np.zeros((FILAS_V1, COLS_V1), dtype=np.float32)
        lo[valido] = self.log_odds[mix[valido], miy[valido]]
        hi[valido] = self.hits[mix[valido], miy[valido]]
        return lo, hi


class RumboV1:
    """Estima el rumbo sin realimentar el corredor previo ni trabarse al volver al frente."""

    def __init__(self):
        self.poses = deque()

    def reset(self):
        self.poses.clear()

    def actualizar(self, origen, frente, sello, fuente_rumbo='auto'):
        vista, _ = _ejes_locales(frente)
        if vista is None:
            vista = np.array([1.0, 0.0])
        if fuente_rumbo == 'mirada':
            return vista, 'mirada'

        xy = np.array([float(origen[0]), float(origen[1])])
        if self.poses and not 0.0 < sello - self.poses[-1][0] <= 0.50:
            self.poses.clear()
        self.poses.append((sello, xy))
        while len(self.poses) > 1 and sello - self.poses[0][0] > 0.42:
            self.poses.popleft()

        t0, p0 = self.poses[0]
        dt_ventana = sello - t0
        avance = xy - p0
        distancia = hypot(float(avance[0]), float(avance[1]))
        if dt_ventana >= 0.20 and distancia >= 0.14:
            # Comprobar que hay desplazamiento reciente (evita retener rumbo al detenerse).
            t_rec, p_rec = t0, p0
            for tk, pk in reversed(self.poses):
                if sello - tk >= 0.08:
                    t_rec, p_rec = tk, pk
                    break
            dt_rec = max(0.08, sello - t_rec)
            vel_rec = hypot(float(xy[0] - p_rec[0]), float(xy[1] - p_rec[1])) / dt_rec
            if vel_rec >= 0.25:
                marcha = avance / distancia
                if float(marcha @ vista) >= cos(radians(40.0)):
                    return marcha, 'desplazamiento'
        return vista, 'mirada'


@dataclass
class MarcaV1:
    id: int
    mundo: tuple
    local: np.ndarray
    fila: int
    inicio: float
    entrada: float
    recortada: bool = False
    retiro: float | None = None
    salida: float = 0.0
    opacidad_retiro: float = 1.0

    def opacidad(self, ahora):
        if self.retiro is not None and ahora >= self.retiro:
            return self.opacidad_retiro * (
                1.0 - _suavizar((ahora - self.retiro) / self.salida) if self.salida else 0.0
            )
        if ahora < self.inicio:
            return 0.0
        return _suavizar((ahora - self.inicio) / self.entrada) if self.entrada else 1.0


class TrayectoV1:
    def __init__(self, origen, rumbo, nivel, lateral=0.0):
        self.origen = origen.copy()
        self.rumbo = rumbo
        self.nivel = nivel
        self.lateral = lateral
        ang = radians(rumbo)
        c, s = cos(ang), sin(ang)
        self.ejes = np.array([[c, -s], [s, c]], dtype=float)
        self.marcas: list[MarcaV1] = []

    def local(self, puntos):
        return np.einsum('...i,ij->...j', puntos[..., :2] - self.origen[:2], self.ejes)

    def mundo_xy(self, frente_loc, lado_loc):
        return self.origen[:2] + frente_loc * self.ejes[:, 0] + lado_loc * self.ejes[:, 1]


def _rejilla_frontal(puntos, clases, base_xy, avance, lateral, memoria=None):
    """Construye la rejilla local de 16 cm alineada con `avance` y centrada en `base_xy`."""
    activos = clases != DESCONOCIDO
    pts_a = puntos[activos]
    cls_a = clases[activos]
    local = (pts_a[:, :2] - base_xy) @ np.stack((avance, lateral), axis=1)
    celdas = np.floor(local * (1.0 / CELDA_V1)).astype(np.int32) + [0, EJE_V1]
    dentro = ((celdas >= 0) & (celdas < [FILAS_V1, COLS_V1])).all(axis=1)
    indices = celdas[:, 0] * COLS_V1 + celdas[:, 1]
    suelo = dentro & (cls_a == SUELO)
    obst = dentro & (cls_a != SUELO)

    n_grid = FILAS_V1 * COLS_V1
    c_ok = np.bincount(indices[suelo], minlength=n_grid).reshape(FILAS_V1, COLS_V1)
    c_bad = np.bincount(indices[obst], minlength=n_grid).reshape(FILAS_V1, COLS_V1)
    bloq_ahora = c_bad > 0
    libres_ahora = (c_ok >= 2) & ~bloq_ahora
    vec = np.pad(libres_ahora, ((1, 1), (0, 0)))
    libres_ahora |= (c_ok == 1) & ~bloq_ahora & vec[:-2] & vec[2:]

    if memoria is None or memoria.ox_idx is None:
        return libres_ahora, bloq_ahora
    lo_mem, hi_mem = memoria.muestrear_rejilla(base_xy, avance, lateral)
    mem_valida = hi_mem >= 0.4
    bloq_mem = mem_valida & (lo_mem > 0.30)
    libre_mem = mem_valida & (lo_mem < -0.40) & ~bloq_mem
    obs_ahora = libres_ahora | bloq_ahora
    bloqueadas = bloq_ahora | (~obs_ahora & bloq_mem)
    libres = (libres_ahora & ~bloqueadas) | (~obs_ahora & libre_mem & ~bloqueadas)
    return libres, bloqueadas


def _corredor_frontal_spans(libres, bloqueadas, frente_usuario_rel=0.0):
    """Evalúa el corredor frontal recto de forma determinista y sin rodeos complejos."""
    fila_inicio = max(0, int(floor(frente_usuario_rel / CELDA_V1)))
    spans = {}
    iniciado = False
    prev_span = None
    puente_usado = False
    centro_lo = EJE_V1 - 3
    centro_hi = EJE_V1 + 3
    eje_f = float(EJE_V1)

    for r in range(fila_inicio, FILAS_V1):
        # Si un obstáculo confirmado bloquea el eje central inmediato, detener.
        candidatos = [
            (a, b) for a, b in tramos(libres[r] & ~bloqueadas[r])
            if b - a >= 3 and a <= centro_hi and b >= centro_lo
        ]
        if prev_span is not None:
            candidatos = [
                (a, b) for a, b in candidatos
                if a < prev_span[1] and b > prev_span[0]
            ]

        if not candidatos:
            if not iniciado:
                # Permitir saltar la zona ciega inicial solo si no hay obstáculo frontal.
                if bloqueadas[r, EJE_V1 - 1:EJE_V1 + 2].any() or (r - fila_inicio) * CELDA_V1 > 1.85:
                    break
                continue
            # Puente puntual de máximo 1 fila (16 cm) sin obstáculos si la fila siguiente continúa.
            if (not puente_usado and r + 1 < FILAS_V1
                    and not bloqueadas[r, EJE_V1 - 1:EJE_V1 + 2].any()):
                sig = [
                    (a, b) for a, b in tramos(libres[r + 1] & ~bloqueadas[r + 1])
                    if b - a >= 3 and a <= centro_hi and b >= centro_lo
                    and a < prev_span[1] and b > prev_span[0]
                ]
                if sig:
                    puente_usado = True
                    spans[r] = prev_span
                    continue
            break

        # Elegir el tramo que mejor contiene el eje central del corredor.
        elegido = min(
            candidatos,
            key=lambda ab: (
                0 if ab[0] <= EJE_V1 < ab[1] else min(abs(ab[0] - eje_f), abs(ab[1] - eje_f)),
                -(ab[1] - ab[0]),
            ),
        )
        spans[r] = elegido
        prev_span = elegido
        iniciado = True
        puente_usado = False
    return spans


def _intervalo_libre_marca(y0, y1, obs_y, eje_lat, margen):
    """Resta intervalos `[oy - margen, oy + margen]` de `[y0, y1]` y devuelve el tramo alrededor de `eje_lat`."""
    if not len(obs_y):
        return y0, y1, False
    cerca = obs_y[(obs_y >= y0 - margen) & (obs_y <= y1 + margen)]
    if not len(cerca):
        return y0, y1, False
    bloque_lo = np.sort(cerca - margen)
    bloque_hi = np.sort(cerca + margen)
    # Comprobar intervalos libres en [y0, y1] fusionando los bloques ordenados.
    # Primero ordenamos pares (lo, hi) por lo:
    orden = np.argsort(cerca)
    cerca_s = cerca[orden]
    cursor = y0
    libres = []
    for oy in cerca_s:
        lo, hi = float(oy - margen), float(oy + margen)
        if lo > cursor + 1e-6:
            libres.append((cursor, min(y1, lo)))
        if hi > cursor:
            cursor = hi
        if cursor >= y1:
            break
    if cursor < y1 - 1e-6:
        libres.append((cursor, y1))
    libres = [(a, b) for a, b in libres if b - a >= LONGITUD_MIN_MARCA]
    if not libres:
        return None, None, True
    # Conservar el intervalo que contiene `eje_lat` o queda centrado dentro de ±0.40 m.
    contiene = [ab for ab in libres if ab[0] <= eje_lat <= ab[1]]
    if contiene:
        a, b = contiene[0]
        return a, b, True
    cercanos = [ab for ab in libres if min(abs(ab[0] - eje_lat), abs(ab[1] - eje_lat)) <= 0.40]
    if not cercanos:
        return None, None, True
    a, b = min(cercanos, key=lambda ab: min(abs(ab[0] - eje_lat), abs(ab[1] - eje_lat)))
    return a, b, True


class AnclajeBasicoV1:
    """Anclaje estable para V1: preserva geometría e IDs, con histéresis asimétrica ante obstáculos y giros."""

    def __init__(self, estilo=Estilo()):
        self.estilo = estilo
        self.trayecto: TrayectoV1 | None = None
        self.retirados: list[TrayectoV1] = []
        self.sentido_giro = 0
        self.ultimo_giro_alto = None
        self.pausa_giro = None
        self.tiempo_giro = 0.0
        self.siguiente_id = 0

    def reset(self, id_base=None):
        if id_base is not None:
            self.siguiente_id = max(self.siguiente_id, id_base)
        self.trayecto = None
        self.retirados = []
        self.sentido_giro = 0
        self.ultimo_giro_alto = None
        self.pausa_giro = None
        self.tiempo_giro = 0.0

    def confirmar_giro(self, rumbo, ahora, ajustes):
        if self.trayecto is None:
            return False
        delta = (rumbo - self.trayecto.rumbo + 180.0) % 360.0 - 180.0
        abs_d = abs(delta)
        zona_muerta = ajustes.get('zona_muerta_deg', 10.0)
        umbral_giro = max(14.0, zona_muerta + 4.0)
        sentido = 1 if delta > 0 else -1

        if abs_d <= zona_muerta or (self.sentido_giro and sentido != self.sentido_giro and abs_d < 165.0):
            self.tiempo_giro = 0.0
            self.ultimo_giro_alto = None
            self.pausa_giro = None

        if abs_d <= umbral_giro:
            if self.ultimo_giro_alto is not None:
                self.pausa_giro = ahora
            self.ultimo_giro_alto = None
            return False

        # Si el trayecto actual se quedó vacío (p. ej. miraba una pared), girar de inmediato.
        if not self.trayecto.marcas:
            return True

        if self.pausa_giro is not None:
            if ahora - self.pausa_giro > 0.16:
                self.tiempo_giro = 0.0
            self.pausa_giro = None

        if self.ultimo_giro_alto is not None:
            intervalo = ahora - self.ultimo_giro_alto
            self.tiempo_giro = self.tiempo_giro + intervalo if 0.0 < intervalo <= 0.36 else 0.0
        self.sentido_giro = sentido
        self.ultimo_giro_alto = ahora

        espera_base = ajustes.get('espera_giro_ms', 400.0) / 1000.0
        factor = 0.30 if abs_d >= 35.0 else 0.55
        return self.tiempo_giro >= espera_base * factor

    def _revalidar_existentes(self, trayecto, posicion, obstaculos, plano, stats):
        frente_u, _ = trayecto.local(posicion)
        obs_loc = trayecto.local(obstaculos) if len(obstaculos) else np.empty((0, 2))
        margen_ret = self.estilo.margen + 0.02
        eje_lat = trayecto.lateral

        seguras: list[MarcaV1] = []
        ref_frente = frente_u
        bloqueado_adelante = False

        for marca in trayecto.marcas:
            prof = float(marca.local[0, 0])
            if prof + MARGEN_PASO_V1 < frente_u:
                stats['marcas_retiradas_paso'] += 1
                continue
            if bloqueado_adelante:
                stats['marcas_retiradas_obstaculo'] += 1
                continue

            # Comprobar consistencia de altura con el plano estimado.
            if plano is not None:
                pts_m = np.asarray(marca.mundo)
                z_pl = plano.altura(pts_m[:, :2])
                if np.max(np.abs(z_pl - pts_m[:, 2])) > 0.06:
                    stats['marcas_retiradas_obstaculo'] += 1
                    continue

            if len(obs_loc):
                # Obstáculo que bloquea el acceso central entre la referencia anterior y esta marca.
                entre = obs_loc[(obs_loc[:, 0] >= ref_frente) & (obs_loc[:, 0] < prof - margen_ret)]
                if len(entre) and np.any(np.abs(entre[:, 1] - eje_lat) <= 0.22):
                    stats['marcas_retiradas_obstaculo'] += 1
                    bloqueado_adelante = True
                    continue

                en_banda = obs_loc[np.abs(obs_loc[:, 0] - prof) <= margen_ret, 1]
                y0, y1 = float(marca.local[0, 1]), float(marca.local[1, 1])
                nuevo_y0, nuevo_y1, tocado = _intervalo_libre_marca(
                    y0, y1, en_banda, eje_lat, margen_ret,
                )
                if nuevo_y0 is None:
                    stats['marcas_retiradas_obstaculo'] += 1
                    if np.any(np.abs(en_banda - eje_lat) <= 0.22):
                        bloqueado_adelante = True
                    continue
                if tocado and (abs(nuevo_y0 - y0) > 1e-4 or abs(nuevo_y1 - y1) > 1e-4):
                    xy_a = trayecto.mundo_xy(prof, nuevo_y0)
                    xy_b = trayecto.mundo_xy(prof, nuevo_y1)
                    za = float(plano.altura(xy_a)) if plano is not None else marca.mundo[0][2]
                    zb = float(plano.altura(xy_b)) if plano is not None else marca.mundo[1][2]
                    marca.mundo = ((*xy_a, za), (*xy_b, zb))
                    marca.local = np.array([[prof, nuevo_y0], [prof, nuevo_y1]])
                    marca.recortada = True
                    stats['marcas_modificadas'] += 1

            seguras.append(marca)
            ref_frente = prof

        trayecto.marcas = seguras

    def _poblar_nuevas(self, trayecto, puntos, clases, posicion, plano, ahora, ajustes,
                       horizonte, memoria, stats, entrada_eff=None):
        frente_u, _ = trayecto.local(posicion)
        existentes = {m.fila: m for m in trayecto.marcas}
        sep = self.estilo.separacion
        fila_min = floor((frente_u + 0.10) / sep) + 1
        if len(trayecto.marcas) >= self.estilo.cantidad and all(
                (fila_min + i) in existentes for i in range(self.estilo.cantidad)):
            return

        fila_base = floor(frente_u / CELDA_V1)
        avance = trayecto.ejes[:, 0]
        lateral = trayecto.ejes[:, 1]
        base_xy = trayecto.mundo_xy(fila_base * CELDA_V1, trayecto.lateral)

        libres, bloqueadas = _rejilla_frontal(
            puntos, clases, base_xy, avance, lateral, memoria=memoria,
        )
        spans = _corredor_frontal_spans(libres, bloqueadas, frente_u - fila_base * CELDA_V1)
        if not spans:
            return

        # Evitar generar filas por encima del horizonte resoluble o más allá de la rejilla.
        max_dist = min(
            frente_u + self.estilo.cantidad * sep + 0.40,
            frente_u + horizonte,
            (fila_base + FILAS_V1 - 1) * CELDA_V1,
        )
        fila_max = int(floor((max_dist + CELDA_V1 / 2) / sep))

        entrada = (ajustes.get('entrada_ms', 300.0) / 1000.0) if entrada_eff is None else entrada_eff
        entrada = min(entrada, 0.14)
        margen_nacer = self.estilo.margen + 0.08
        mitad_estilo = self.estilo.longitud / 2.0
        nuevas = 0
        conteo = 0
        ultima_fila_bloqueada = False

        for fila in range(fila_min, fila_max + 1):
            if conteo >= self.estilo.cantidad:
                break
            if fila in existentes:
                conteo += 1
                continue
            if ultima_fila_bloqueada:
                break

            dist = fila * sep - CELDA_V1 / 2
            if dist <= frente_u + 0.10:
                continue
            rel_r = (dist - fila_base * CELDA_V1) / CELDA_V1
            r = int(floor(rel_r + 1e-8))
            if r < 0 or r >= FILAS_V1 or r not in spans:
                # Si la fila de corredor terminó antes de esta distancia, no crear más adelante.
                if spans and r > max(spans):
                    ultima_fila_bloqueada = True
                continue

            offset = dist - (fila_base + r) * CELDA_V1
            seguras_col = (libres[r] & ~bloqueadas[r]).copy()
            if offset < margen_nacer and r > 0:
                seguras_col &= ~bloqueadas[r - 1]
                if offset < self.estilo.margen:
                    seguras_col &= libres[r - 1]
            if CELDA_V1 - offset < margen_nacer and r + 1 < FILAS_V1:
                seguras_col &= ~bloqueadas[r + 1]
                if CELDA_V1 - offset < self.estilo.margen:
                    seguras_col &= libres[r + 1]

            span_c = next(((a, b) for a, b in tramos(seguras_col) if a <= EJE_V1 < b), None)
            if span_c is None:
                # Permitir pequeño desplazamiento central dentro del tramo del corredor.
                span_cor = spans[r]
                span_c = next(
                    ((a, b) for a, b in tramos(seguras_col)
                     if b - a >= 3 and a < span_cor[1] and b > span_cor[0]
                     and a <= EJE_V1 + 2 and b >= EJE_V1 - 2),
                    None,
                )
            if span_c is None:
                continue

            bajo, alto = span_c
            margen_bajo = margen_nacer + (0.04 if bajo > 0 and bloqueadas[r, bajo - 1] else 0.0)
            margen_alto = margen_nacer + (0.04 if alto < COLS_V1 and bloqueadas[r, alto] else 0.0)
            y_disp_lo = trayecto.lateral + (bajo - EJE_V1) * CELDA_V1 + margen_bajo
            y_disp_hi = trayecto.lateral + (alto - EJE_V1) * CELDA_V1 - margen_alto
            if y_disp_hi - y_disp_lo < LONGITUD_MIN_MARCA:
                continue

            # Centrar en `trayecto.lateral` con longitud constante `estilo.longitud` cuando quepa.
            a_lat = max(y_disp_lo, trayecto.lateral - mitad_estilo)
            b_lat = min(y_disp_hi, trayecto.lateral + mitad_estilo)
            if b_lat - a_lat < LONGITUD_MIN_MARCA:
                continue

            xy_a = trayecto.mundo_xy(dist, a_lat)
            xy_b = trayecto.mundo_xy(dist, b_lat)
            za = float(plano.altura(xy_a)) if plano is not None else trayecto.nivel
            zb = float(plano.altura(xy_b)) if plano is not None else trayecto.nivel
            inicio = ahora + nuevas * min(ESCALON_V1, entrada)
            marca = MarcaV1(
                id=self.siguiente_id,
                mundo=((*xy_a, za), (*xy_b, zb)),
                local=np.array([[dist, a_lat], [dist, b_lat]]),
                fila=fila,
                inicio=inicio,
                entrada=entrada,
            )
            self.siguiente_id += 1
            nuevas += 1
            conteo += 1
            stats['marcas_creadas'] += 1
            trayecto.marcas.append(marca)

        trayecto.marcas.sort(key=lambda m: m.fila)
        if len(trayecto.marcas) > self.estilo.cantidad:
            trayecto.marcas = trayecto.marcas[:self.estilo.cantidad]

    def actualizar(self, puntos, clases, posicion, frente, captura, ajustes, plano,
                   presentacion=None, horizonte=5.2, memoria=None):
        ahora = captura if presentacion is None else presentacion
        stats = {
            'marcas_creadas': 0,
            'marcas_modificadas': 0,
            'marcas_retiradas_paso': 0,
            'marcas_retiradas_obstaculo': 0,
            'giros_confirmados': 0,
        }
        if hypot(float(frente[0]), float(frente[1])) < 1e-6:
            return stats

        rumbo = degrees(atan2(frente[1], frente[0]))
        suelos = puntos[clases == SUELO, 2]
        if self.trayecto is None:
            if not len(suelos):
                return stats
            self.trayecto = TrayectoV1(posicion, rumbo, float(np.median(suelos)))

        otros = (clases != SUELO) & (clases != DESCONOCIDO)
        pts_otros = puntos[otros]
        if len(pts_otros):
            z_rel = pts_otros[:, 2] - (
                self.trayecto.nivel if plano is None else plano.altura(pts_otros[:, :2])
            )
            obstaculos = pts_otros[z_rel <= 2.3]
        else:
            obstaculos = pts_otros

        self._revalidar_existentes(self.trayecto, posicion, obstaculos, plano, stats)
        for ret in self.retirados:
            self._revalidar_existentes(ret, posicion, obstaculos, plano, stats)

        if self.confirmar_giro(rumbo, captura, ajustes) and len(suelos):
            nuevo = TrayectoV1(posicion, rumbo, float(np.median(suelos)))
            self._poblar_nuevas(
                nuevo, puntos, clases, posicion, plano, ahora, ajustes,
                horizonte, memoria, stats,
            )
            if nuevo.marcas:
                self._adoptar(nuevo, ahora, ajustes)
                self.sentido_giro = 0
                self.ultimo_giro_alto = None
                self.tiempo_giro = 0.0
                stats['giros_confirmados'] = 1
                return stats

        # Recentrado lateral suave: conserva marcas válidas que cubran la nueva posición lateral.
        lado = float(self.trayecto.local(posicion)[1])
        if abs(lado - self.trayecto.lateral) >= 0.55:
            nuevo_lat = floor(lado / CELDA_V1 + 0.5) * CELDA_V1
            conservadas = []
            descartadas = []
            for m in self.trayecto.marcas:
                if m.local[0, 1] <= nuevo_lat - 0.35 and m.local[1, 1] >= nuevo_lat + 0.35:
                    conservadas.append(m)
                else:
                    descartadas.append(m)
            if descartadas:
                salida = min(ajustes.get('salida_ms', 380.0) / 1000.0, 0.16)
                fantasma = TrayectoV1(
                    self.trayecto.origen, self.trayecto.rumbo, self.trayecto.nivel,
                    self.trayecto.lateral,
                )
                for idx, m in enumerate(descartadas):
                    retiro = ahora + idx * min(ESCALON_V1, salida)
                    m.opacidad_retiro = m.opacidad(retiro)
                    m.retiro = retiro
                    m.salida = salida
                fantasma.marcas = descartadas
                self.retirados.append(fantasma)
            self.trayecto.marcas = conservadas
            self.trayecto.lateral = nuevo_lat

        self._poblar_nuevas(
            self.trayecto, puntos, clases, posicion, plano, ahora, ajustes,
            horizonte, memoria, stats,
        )
        return stats

    def _adoptar(self, nuevo, ahora, ajustes):
        salida = min(ajustes.get('salida_ms', 380.0) / 1000.0, 0.16)
        for indice, marca in enumerate(self.trayecto.marcas):
            retiro = ahora + indice * min(ESCALON_V1, salida)
            marca.opacidad_retiro = marca.opacidad(retiro)
            marca.retiro = retiro
            marca.salida = salida
        if self.trayecto.marcas:
            self.retirados.append(self.trayecto)
        self.trayecto = nuevo

    def visibles(self, ahora):
        for trayecto in self.retirados:
            trayecto.marcas = [
                m for m in trayecto.marcas
                if m.retiro is not None and ahora < m.retiro + m.salida
            ]
        self.retirados = [t for t in self.retirados if t.marcas]
        actuales = [] if self.trayecto is None else self.trayecto.marcas[:self.estilo.cantidad]
        salientes = (m for t in self.retirados for m in t.marcas)
        fundidos = [(m, m.opacidad(ahora)) for m in salientes]
        fundidos.sort(key=lambda par: (par[1], par[0].retiro), reverse=True)
        activos = [(m, m.opacidad(ahora)) for m in actuales]
        for marca, opacidad in activos + fundidos[:self.estilo.cantidad]:
            if opacidad > 0.0:
                yield marca.id, marca.mundo, opacidad


def trazar_dinamico_v1(puntos, clases, origen, frente, estilo=Estilo(), plano=None,
                       horizonte=5.2, memoria=None):
    """Genera las marcas del corredor frontal sencillo para un fotograma (modo dinámico)."""
    avance, lateral = _ejes_locales(frente)
    if avance is None or plano is None or np.count_nonzero(clases == SUELO) < 12:
        return []
    libres, bloqueadas = _rejilla_frontal(
        puntos, clases, origen[:2], avance, lateral, memoria=memoria,
    )
    spans = _corredor_frontal_spans(libres, bloqueadas, 0.0)
    if not spans:
        return []

    distancias = np.arange(
        estilo.separacion - CELDA_V1 / 2,
        min(horizonte, FILAS_V1 * CELDA_V1),
        estilo.separacion,
    )
    margen = estilo.margen + 0.08
    mitad = estilo.longitud / 2.0
    extremos = []
    for dist in distancias:
        if len(extremos) >= 2 * estilo.cantidad:
            break
        r = int(dist / CELDA_V1 + 1e-8)
        if r not in spans:
            continue
        offset = dist - r * CELDA_V1
        seguras_col = (libres[r] & ~bloqueadas[r]).copy()
        if offset < margen and r > 0:
            seguras_col &= ~bloqueadas[r - 1]
            if offset < estilo.margen:
                seguras_col &= libres[r - 1]
        if CELDA_V1 - offset < margen and r + 1 < FILAS_V1:
            seguras_col &= ~bloqueadas[r + 1]
            if CELDA_V1 - offset < estilo.margen:
                seguras_col &= libres[r + 1]
        span_c = next(((a, b) for a, b in tramos(seguras_col) if a <= EJE_V1 < b), None)
        if span_c is None:
            span_cor = spans[r]
            span_c = next(
                ((a, b) for a, b in tramos(seguras_col)
                 if b - a >= 3 and a < span_cor[1] and b > span_cor[0]
                 and a <= EJE_V1 + 2 and b >= EJE_V1 - 2),
                None,
            )
        if span_c is None:
            continue
        bajo, alto = span_c
        margen_bajo = margen + (0.04 if bajo > 0 and bloqueadas[r, bajo - 1] else 0.0)
        margen_alto = margen + (0.04 if alto < COLS_V1 and bloqueadas[r, alto] else 0.0)
        a_lat = max((bajo - EJE_V1) * CELDA_V1 + margen_bajo, -mitad)
        b_lat = min((alto - EJE_V1) * CELDA_V1 - margen_alto, mitad)
        if b_lat - a_lat < LONGITUD_MIN_MARCA:
            continue
        xy = origen[:2] + dist * avance + np.array([a_lat, b_lat])[:, None] * lateral
        extremos.extend((*p, float(z)) for p, z in zip(xy, plano.altura(xy)))
    return extremos


class MotorBasicoV1:
    """Orquestador completo del Modo de Asistencia Básica V1."""

    def __init__(self, estilo=Estilo(), id_base=0):
        self.estilo = estilo
        self.memoria = MemoriaLigeraV1()
        self.rumbo = RumboV1()
        self.anclaje = AnclajeBasicoV1(estilo)
        self.anclaje.siguiente_id = id_base
        self.superficie = None
        self.ultimo_plano_t = None
        self.frame_idx = 0
        self.extremos_dinamicos = []

    def reset(self, id_base=None):
        if id_base is not None:
            self.anclaje.siguiente_id = max(self.anclaje.siguiente_id, id_base)
        self.memoria.reset()
        self.rumbo.reset()
        self.anclaje.reset(self.anclaje.siguiente_id)
        self.superficie = None
        self.ultimo_plano_t = None
        self.frame_idx = 0
        self.extremos_dinamicos = []

    def set_estilo(self, estilo):
        if estilo != self.estilo:
            self.estilo = estilo
            self.anclaje.estilo = estilo

    def procesar(self, puntos, rgb, origen, frente, captura_s, tolerancia, pendiente,
                 altura_camara, filtro_verde, exigir_cesped, ajustes_anclaje,
                 modo='anclado', fuente_rumbo='auto', usar_memoria=True, presentacion_s=None):
        """Ejecuta percepción, memoria ligera, rumbo y trazado/anclaje en V1."""
        self.frame_idx += 1
        previa = self.superficie
        if self.ultimo_plano_t is None or (captura_s - self.ultimo_plano_t) > 0.50:
            previa = None

        clases, plano, diag = segmentar_v1(
            puntos, rgb, origen, tolerancia, pendiente, filtro_verde,
            previa, altura_camara, exigir_cesped, frame_idx=self.frame_idx,
        )

        n_suelo = int(np.count_nonzero(clases == SUELO))
        if plano is None or n_suelo == 0:
            # Retirada inmediata ante pérdida de puntos o fallo de exigencia de césped.
            if (len(puntos) == 0 or diag.get('exigir_cesped_fallo')
                    or self.ultimo_plano_t is None
                    or (captura_s - self.ultimo_plano_t) > 0.20):
                self.reset()
                return clases, None, {
                    'puntos': len(clases),
                    'puntos_suelo': 0,
                    'puntos_desconocidos': int(np.count_nonzero(clases == DESCONOCIDO)),
                    'tramos_suelo': 0,
                    'celdas_memoria': 0,
                    'rumbo': 'mirada',
                    'valido': False,
                    'gracia': False,
                }
            # Gracia breve (<= 200 ms) ante fotograma aislado sin plano en espacio previamente válido.
            return clases, self.superficie, {
                'puntos': len(clases),
                'puntos_suelo': 0,
                'puntos_desconocidos': int(np.count_nonzero(clases == DESCONOCIDO)),
                'tramos_suelo': 0,
                'celdas_memoria': self.memoria.celdas_activas() if usar_memoria else 0,
                'rumbo': 'mirada',
                'valido': False,
                'gracia': True,
            }

        self.superficie = plano
        self.ultimo_plano_t = captura_s
        horizonte = diag['horizonte_seguro']

        if usar_memoria:
            self.memoria.actualizar(puntos, clases, origen, captura_s, plano)
            mem_activa = self.memoria
            celdas_mem = self.memoria.celdas_activas()
        else:
            mem_activa = None
            celdas_mem = 0

        frente_dir, fuente = self.rumbo.actualizar(origen, frente, captura_s, fuente_rumbo)
        frente_3d = np.array([frente_dir[0], frente_dir[1], 0.0])

        detalle = {
            'puntos': len(clases),
            'puntos_suelo': n_suelo,
            'puntos_desconocidos': int(np.count_nonzero(clases == DESCONOCIDO)),
            'tramos_suelo': 0,
            'celdas_memoria': celdas_mem,
            'horizonte_m': round(horizonte, 2),
            'rumbo': fuente,
            'valido': True,
            'gracia': False,
        }

        if modo == 'anclado':
            stats = self.anclaje.actualizar(
                puntos, clases, origen, frente_3d, captura_s, ajustes_anclaje,
                plano, presentacion=presentacion_s, horizonte=horizonte, memoria=mem_activa,
            )
            detalle.update(stats)
        else:
            extremos = trazar_dinamico_v1(
                puntos, clases, origen, frente_3d, self.estilo, plano,
                horizonte=horizonte, memoria=mem_activa,
            )
            self.extremos_dinamicos = []
            if extremos:
                direccion = frente_dir
                for a, b in zip(extremos[::2], extremos[1::2]):
                    dist = float((np.asarray(a[:2]) - origen[:2]) @ direccion)
                    fila = round((dist + CELDA_V1 / 2) / self.estilo.separacion)
                    self.extremos_dinamicos.append((self.anclaje.siguiente_id + fila, (a, b)))
        return clases, plano, detalle

    def visibles(self, ahora_s, modo='anclado'):
        if modo == 'dinamico':
            return ((i, par, 1.0) for i, par in self.extremos_dinamicos)
        return self.anclaje.visibles(ahora_s)
