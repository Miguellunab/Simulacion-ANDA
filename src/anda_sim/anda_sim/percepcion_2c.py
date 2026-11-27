"""Percepción geométrica robusta (Fase 2C): plano guiado por gravedad, filtro óptico y escalones."""

from __future__ import annotations

from math import cos, radians

import numpy as np

from .geometria import DESCONOCIDO, OBSTACULO, SUELO
from .percepcion import Plano, Superficie, TramoSuelo, ajustar_plano, bandas, indices_xy


CELDA_ESCALON = 0.12
PASO_ANGULAR = 0.0072


def ajustar_plano_2c(puntos, origen, tolerancia, pendiente, altura_camara=1.65, anterior=None,
                     margen_altura=0.34):
    """Estima el plano del suelo usando histograma 1D guiado por gravedad y Huber-IRLS."""
    if len(puntos) < 30:
        return None
    rel = puntos - origen
    if len(rel) > 3000:
        rel = rel[::max(1, len(rel) // 3000)]
    r_xy = np.hypot(rel[:, 0], rel[:, 1])
    banda_z = margen_altura + 0.14
    en_banda = (np.abs(-rel[:, 2] - altura_camara) <= banda_z) & (r_xy <= 6.5)
    if np.count_nonzero(en_banda) < 26:
        return None

    cercanos = en_banda & (r_xy <= 2.2)
    if np.count_nonzero(cercanos) < 40:
        cercanos = en_banda & (r_xy <= 3.6)
    mask_init = cercanos if np.count_nonzero(cercanos) >= 40 else en_banda
    pts_init = rel[mask_init]
    r_init = r_xy[mask_init]

    indice_init = indices_xy(pts_init[:, :2], 0.16)
    dens_init = np.bincount(indice_init)
    pesos_init = 1.0 / (np.sqrt(dens_init[indice_init]) * (1.0 + (r_init / 1.8) ** 2))

    z_min = -(altura_camara + banda_z)
    z_max = -(altura_camara - banda_z)
    edges = np.arange(z_min - 0.01, z_max + 0.03, 0.02)
    if len(edges) < 4:
        return None
    hist, _ = np.histogram(pts_init[:, 2], bins=edges, weights=pesos_init)
    hist_s = np.convolve(hist, [0.25, 0.5, 0.25], mode='same')
    if float(hist_s.max()) <= 1e-8:
        return None

    centros = 0.5 * (edges[:-1] + edges[1:])
    if anterior is not None:
        z_prior_rel = float(anterior.altura(origen[:2]) - origen[2])
        score = hist_s * (1.0 + 0.7 * np.exp(-0.5 * ((centros - z_prior_rel) / 0.12) ** 2))
    else:
        score = hist_s

    plausibles = np.abs(-centros - altura_camara) <= (margen_altura + 0.05)
    picos = np.flatnonzero(plausibles & (score >= 0.22 * float(score.max())))
    if not len(picos):
        return None
    idx_pico = int(picos[0])
    lo = max(0, idx_pico - 1)
    hi = min(len(score), idx_pico + 5)
    ventana = np.where(plausibles[lo:hi], score[lo:hi], -1.0)
    idx_pico = lo + int(np.argmax(ventana))
    z0 = float(centros[idx_pico])

    pts_sub = rel[en_banda]
    r_sub = r_xy[en_banda]
    if len(pts_sub) > 1500:
        step = max(1, len(pts_sub) // 1500)
        pts_sub = pts_sub[::step]
        r_sub = r_sub[::step]

    inliers = np.abs(pts_sub[:, 2] - z0) <= 0.038
    if np.count_nonzero(inliers) < 26:
        inliers = np.abs(pts_sub[:, 2] - z0) <= 0.075
    if np.count_nonzero(inliers) < 26:
        return None

    p_init = pts_sub[inliers]
    if np.linalg.eigvalsh(np.cov(p_init[:, :2].T))[0] < 0.004:
        return None

    idx_sub = indices_xy(pts_sub[:, :2], 0.16)
    dens_sub = np.bincount(idx_sub)
    w_dist = 1.0 / (np.sqrt(dens_sub[idx_sub]) * (1.0 + (r_sub / 2.0) ** 2))

    matriz = np.column_stack((pts_sub[:, 0], pts_sub[:, 1], np.ones(len(pts_sub))))
    y_z = pts_sub[:, 2]
    reg = np.diag([0.12, 0.22, 0.0])
    coef = np.array([0.0, 0.0, z0])
    delta_huber = 0.015
    corte_res = max(0.045, 1.5 * tolerancia)
    for it in range(4):
        res = y_z - matriz @ coef
        abs_r = np.abs(res)
        if it == 0:
            en_ventana = inliers
        else:
            en_ventana = abs_r <= corte_res
            if np.count_nonzero(en_ventana) < 26:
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
        inliers_horiz = pts_sub[np.abs(pts_sub[:, 2] - z0) <= max(0.055, tolerancia * 1.5)]
        if len(inliers_horiz) < 26 or np.linalg.eigvalsh(np.cov(inliers_horiz[:, :2].T))[0] < 0.004:
            return None
        normal = np.array([0.0, 0.0, 1.0])
        c = float(np.median(inliers_horiz[:, 2]))

    holgura = -float(c)
    if abs(holgura - altura_camara) >= margen_altura:
        return None

    plano = Plano(normal, np.array([origen[0], origen[1], origen[2] + c]))
    margen_final = max(0.055, tolerancia * 1.5)
    if np.count_nonzero(np.abs(plano.distancia(pts_sub + origen)) <= margen_final) < 26:
        return None
    return plano


def estabilizar_plano_2c(actual, anterior, origen):
    if anterior is None:
        return actual
    xy = origen[:2]
    ultima = float(anterior.altura(xy))
    nueva = float(actual.altura(xy))
    if abs(ultima - nueva) > 0.08 or float(actual.normal @ anterior.normal) < cos(radians(6.0)):
        return actual
    normal = 0.55 * anterior.normal + 0.45 * actual.normal
    normal /= np.linalg.norm(normal)
    return Plano(normal, np.r_[xy, 0.55 * ultima + 0.45 * nueva])


def estimar_ruido_vertical(residuos, r_xy, tolerancia):
    """Autocalibra sigma_vert(r) = sigma_0 + sigma_2 * r^2 usando la cola no positiva (inmune a rampas/escalones)."""
    # La mitad inferior (res <= 0) no contiene escalones ni rampas ascendentes; el piso tiene ruido simétrico.
    inliers = (residuos >= -0.14) & (residuos <= 0.045)
    neg = (residuos >= -0.14) & (residuos < 0.0)
    usar = neg if np.count_nonzero(neg) >= 60 else inliers
    n_in = int(np.count_nonzero(usar))
    if n_in < 30:
        sig0 = max(0.008, tolerancia * 0.25)
        return (sig0, 0.0, 0.0), 4.8

    step = max(1, n_in // 3000)
    res_in = residuos[usar][::step]
    r_in = r_xy[usar][::step]
    mad_all = 1.4826 * float(np.median(np.abs(res_in)))

    cerca = r_in < 2.3
    lejos = r_in >= 2.5
    sig_0 = max(0.006, min(0.065, mad_all))
    sig_2 = 0.0
    if np.count_nonzero(cerca) >= 20 and np.count_nonzero(lejos) >= 20:
        mad_cerca = 1.4826 * float(np.median(np.abs(res_in[cerca])))
        mad_lejos = 1.4826 * float(np.median(np.abs(res_in[lejos])))
        r_c = float(np.median(r_in[cerca]))
        r_l = float(np.median(r_in[lejos]))
        if mad_lejos > mad_cerca * 1.25 + 0.004 and r_l > r_c + 0.4:
            sig_2 = max(0.0, (mad_lejos - mad_cerca) / max(1.0, r_l**2 - r_c**2))
            sig_0 = max(0.006, mad_cerca - sig_2 * r_c**2)

    if sig_2 > 0.0008 and sig_0 < 0.055:
        horizonte = float(np.clip(np.sqrt((0.055 - sig_0) / sig_2), 2.7, 5.0))
    else:
        horizonte = 5.0
    return (sig_0, 0.0, sig_2), horizonte


def _sigma_en_radio(sigma_params, r):
    s0, s1, s2 = sigma_params
    return np.maximum(0.006, s0 + s1 * r + s2 * (r ** 2))


def _ajustar_rampa_rapida(candidatos, alzado_cand, origen, tolerancia, pendiente, base, sigma_est):
    """Ajuste rápido de plano inclinado en 1-2 ms sin contaminarse con el descanso superior."""
    if len(candidatos) < 90:
        return None
    # En una rampa con descanso, el tramo inferior (alzado <= 0.20 m) evita mezclar la pendiente con el descanso.
    bajos = (alzado_cand >= 0.018) & (alzado_cand <= 0.20)
    semilla = candidatos[bajos] if np.count_nonzero(bajos) >= 80 else candidatos
    if len(semilla) > 800:
        semilla = semilla[::max(1, len(semilla) // 800)]
    rel = semilla - origen
    idx_s = indices_xy(rel[:, :2], 0.16)
    pesos = 1.0 / np.sqrt(np.bincount(idx_s)[idx_s])
    rng = np.random.default_rng(17)
    idx = rng.choice(len(rel), size=(48, 3), p=pesos / pesos.sum())
    a, b, c = rel[idx].transpose(1, 0, 2)
    normales = np.cross(b - a, c - a)
    normas = np.linalg.norm(normales, axis=1)
    vertical = cos(radians(pendiente))
    buenas = (normas > 1e-6) & (np.abs(normales[:, 2]) >= vertical * normas)
    if not np.any(buenas):
        return None
    normales = normales[buenas] / normas[buenas, None]
    normales *= np.sign(normales[:, 2:3])
    inclinadas = (normales @ base.normal) <= cos(radians(3.5))
    if not np.any(inclinadas):
        return None
    normales = normales[inclinadas]
    alturas = np.einsum('ij,ij->i', normales, a[buenas][inclinadas])

    tol = max(0.026, min(tolerancia, 2.2 * sigma_est) if sigma_est < 0.015 else 2.2 * sigma_est)
    res_norm = np.abs(np.einsum('ij,kj->ik', rel, normales) - alturas) / tol
    afinidad = np.maximum(0.0, 1.0 - res_norm ** 2)
    cobertura = np.einsum('ij,i->j', afinidad, pesos)
    mejor = int(np.argmax(cobertura))
    inliers = res_norm[:, mejor] <= 1.0
    if np.count_nonzero(inliers) < 40:
        return None

    # Refinar sobre todos los candidatos de rampa consistentes con el plano candidato (evita sesgo del subconjunto).
    rel_all = (candidatos - origen) if len(candidatos) <= 1600 else (candidatos[::max(1, len(candidatos) // 1600)] - origen)
    n_cand = normales[mejor]
    d_cand = alturas[mejor]
    in_all = np.abs(rel_all @ n_cand - d_cand) <= tol
    p_in = rel_all[in_all] if np.count_nonzero(in_all) >= 60 else rel[inliers]
    if np.linalg.eigvalsh(np.cov(p_in[:, :2].T))[0] < 0.004:
        return None
    matriz = np.column_stack((p_in[:, 0], p_in[:, 1], np.ones(len(p_in))))
    y_z = p_in[:, 2]
    coef, *_ = np.linalg.lstsq(matriz, y_z, rcond=None)
    for _ in range(3):
        r = np.abs(y_z - matriz @ coef)
        w = np.where(r <= 0.020, 1.0, 0.020 / np.maximum(r, 1e-6))
        mw = matriz * w[:, None]
        try:
            coef = np.linalg.solve(mw.T @ matriz + np.diag([1e-4, 1e-4, 0.0]), mw.T @ y_z)
        except np.linalg.LinAlgError:
            break
    normal = np.array([-coef[0], -coef[1], 1.0])
    normal /= np.linalg.norm(normal)
    if normal[2] < vertical or float(normal @ base.normal) > cos(radians(3.5)):
        return None
    return Plano(normal, np.array([origen[0], origen[1], origen[2] + coef[2]]))


def extender_relieve_2c(puntos, origen, base, cerca, espesores, tolerancia, pendiente,
                        altura_camara, sigma_est, anterior=None):
    """Habilita rampa ascendente y descanso manteniendo validación estricta de contacto."""
    if sigma_est > 0.032:
        return ()
    alzado = puntos[:, 2] - base.altura(puntos[:, :2])
    posibles = (alzado > 0.018) & (alzado < 0.65)
    candidatos = puntos[posibles]
    alzado_c = alzado[posibles]
    if len(candidatos) < 95:
        return ()
    if len(candidatos) > 3500:
        paso_c = max(1, len(candidatos) // 3500)
        candidatos_col = candidatos[::paso_c]
        alzado_col = alzado_c[::paso_c]
    else:
        candidatos_col = candidatos
        alzado_col = alzado_c
    if np.count_nonzero(alzado_col > 0.090) < 18:
        return ()

    columnas = indices_xy(candidatos_col[:, :2] - origen[:2], 0.14)
    bajas = np.full(int(columnas.max()) + 1, np.inf)
    altas = np.full_like(bajas, -np.inf)
    np.minimum.at(bajas, columnas, candidatos_col[:, 2])
    np.maximum.at(altas, columnas, candidatos_col[:, 2])
    limite_col = max(0.082, 4.2 * sigma_est)
    planas = (altas - bajas)[columnas] < limite_col
    candidatos_col = candidatos_col[planas]
    alzado_col = alzado_col[planas]
    if len(candidatos_col) < 70 or np.count_nonzero(alzado_col > 0.090) < 18:
        return ()

    rampa = _ajustar_rampa_rapida(candidatos_col, alzado_col, origen, tolerancia, pendiente,
                                  base, sigma_est)
    if rampa is None:
        return ()

    esp_rampa = np.maximum(espesores, 2.4 * sigma_est)
    apoyos = posibles & (np.abs(rampa.distancia(puntos)) <= esp_rampa)
    apoyo = puntos[apoyos]
    if len(apoyo) < 90 or np.count_nonzero(apoyos & (alzado > 0.09)) < 22:
        return ()

    continuidad_previa = False
    if anterior is not None and anterior.tramos:
        prev_plano = anterior.tramos[0].plano
        centro_prev = 0.5 * (anterior.tramos[0].minimo + anterior.tramos[0].maximo)
        if (float(rampa.normal @ prev_plano.normal) >= cos(radians(3.5))
                and abs(float(rampa.altura(centro_prev) - prev_plano.altura(centro_prev))) <= 0.05):
            continuidad_previa = True

    if not continuidad_previa:
        if (np.count_nonzero(cerca) < 40
                or np.count_nonzero(apoyos & (alzado < 0.070)) < 12):
            return ()
        union = puntos[cerca & (np.abs(rampa.distancia(puntos)) < max(0.036, 2.2 * sigma_est)), :2]
        if len(union) < 12:
            return ()
        contacto = apoyo[alzado[apoyos] < 0.070, :2]
        cerca_union = np.maximum(contacto.min(axis=0) - 0.16, union.min(axis=0))
        lejos_union = np.minimum(contacto.max(axis=0) + 0.16, union.max(axis=0))
        if np.any(cerca_union > lejos_union):
            return ()

    xy = apoyo[:, :2]

    tramo = TramoSuelo(rampa, xy.min(axis=0) - 0.08, xy.max(axis=0) + 0.08, 0.012)
    gradiente = -rampa.normal[:2] / rampa.normal[2] + base.normal[:2] / base.normal[2]
    norma_grad = float(np.linalg.norm(gradiente))
    if norma_grad < 1e-6:
        return (tramo,)
    direccion = gradiente / norma_grad
    eje_lado = np.array([-direccion[1], direccion[0]])
    elevada = xy[alzado[apoyos] > 0.075]
    ancho = np.diff(np.percentile(elevada @ eje_lado, [10, 90]))[0]
    largo = np.diff(np.percentile(elevada @ direccion, [10, 90]))[0]
    if ancho < 0.34 or largo < 0.24:
        return ()

    eje = xy @ direccion
    extremo = np.percentile(eje, 99)
    cota = float(np.median(apoyo[eje >= extremo - 0.14, 2]))
    xy_todos = puntos[:, :2]
    eje_todos = np.einsum('ij,j->i', xy_todos, direccion)
    lado = xy @ eje_lado
    lado_todos = xy_todos @ eje_lado
    tol_desc = max(min(0.032, tolerancia), min(0.056, 2.4 * sigma_est))
    en_banda_desc = ((eje_todos >= extremo - 0.15) & (eje_todos <= extremo + 2.2)
                     & (lado.min() - 0.04 <= lado_todos) & (lado_todos <= lado.max() + 0.04))
    descanso = en_banda_desc & (np.abs(puntos[:, 2] - cota) < tol_desc)
    if np.count_nonzero(descanso) >= 30:
        cota = float(np.median(puntos[descanso, 2]))
        descanso = en_banda_desc & (np.abs(puntos[:, 2] - cota) < tol_desc)
    extension = puntos[descanso]
    if (len(extension) >= 75 and np.count_nonzero(descanso & (eje_todos <= extremo + 0.15)) >= 10
            and np.count_nonzero(descanso & (eje_todos >= extremo + 0.27)) >= 25):
        plano = Plano(np.array([0.0, 0.0, 1.0]), np.median(extension, axis=0))
        return tramo, TramoSuelo(plano, extension[:, :2].min(axis=0) - 0.04,
                                 extension[:, :2].max(axis=0) + 0.04, 0.06)
    return (tramo,)


def filtrar_coherencia_optica(puntos_cam, candidatos, puntos_mundo=None, origen=None):
    """Confirma obstáculos con soporte >= 2 en vecindad angular 4-conectada sin usar `pixel`."""
    if not np.any(candidatos):
        return candidatos
    if puntos_cam is None:
        if puntos_mundo is None or origen is None:
            return candidatos
        idx = indices_xy(puntos_mundo[:, :2] - origen[:2], 0.10)
        votos = np.bincount(idx[candidatos], minlength=int(idx.max()) + 1)
        return candidatos & (votos[idx] >= 2)

    z = np.maximum(0.10, puntos_cam[:, 2])
    u = puntos_cam[:, 0] / z
    v = puntos_cam[:, 1] / z
    cand_idx = np.flatnonzero(candidatos)
    u_c = np.clip(u[cand_idx], -2.5, 2.5)
    v_c = np.clip(v[cand_idx], -2.5, 2.5)
    iu = np.floor((u_c - float(u_c.min())) / PASO_ANGULAR).astype(np.int32)
    iv = np.floor((v_c - float(v_c.min())) / PASO_ANGULAR).astype(np.int32)
    h_g = int(iv.max()) + 1
    w_g = int(iu.max()) + 1
    if h_g > 900 or w_g > 900:
        return candidatos

    flat = (iv + 1) * (w_g + 2) + (iu + 1)
    grid = np.bincount(flat, minlength=(h_g + 2) * (w_g + 2)).reshape(h_g + 2, w_g + 2)
    soporte_4 = (
        grid[1:-1, 1:-1] + grid[:-2, 1:-1] + grid[2:, 1:-1]
        + grid[1:-1, :-2] + grid[1:-1, 2:]
    )
    coherentes = soporte_4[iv, iu] >= 2
    salida = np.zeros_like(candidatos)
    salida[cand_idx[coherentes]] = True
    return salida


def segmentar_2c(puntos, rgb, origen, tolerancia, pendiente, filtro_verde, anterior=None,
                 altura_camara=1.65, exigir_cesped=False, puntos_cam=None):
    """Segmenta suelo, rampas, obstáculos, escalones bajos y reflejos en Fase 2C."""
    clases = np.full(len(puntos), DESCONOCIDO, dtype=np.uint32)
    diag = {
        'sigma_params': (max(0.008, tolerancia * 0.25), 0.0, 0.0),
        'horizonte_seguro': 5.0,
        'residuos': np.zeros(len(puntos), dtype=np.float32),
        'celdas_escalon': 0,
    }
    if len(puntos) < 30:
        return clases, None, diag

    previa = anterior.base if anterior is not None else None
    base = ajustar_plano_2c(puntos, origen, tolerancia, pendiente, altura_camara, previa)
    if base is None:
        return clases, None, diag

    base = estabilizar_plano_2c(base, previa, origen)
    r_xy = np.hypot(puntos[:, 0] - origen[0], puntos[:, 1] - origen[1])
    res_base = puntos[:, 2] - base.altura(puntos[:, :2])
    sigma_params, horizonte = estimar_ruido_vertical(res_base, r_xy, tolerancia)
    sigma_pts = _sigma_en_radio(sigma_params, r_xy)
    sigma_est = float(np.median(sigma_pts))

    banda_base = np.minimum(0.058, tolerancia * (0.70 + 0.12 * r_xy))
    espesores = np.maximum(banda_base, np.sqrt(0.024**2 + (2.0 * sigma_pts)**2))
    verde = np.zeros(len(puntos), dtype=bool)
    if (filtro_verde or exigir_cesped) and rgb is not None:
        r, g, b = rgb.astype(np.int16).T
        verde = (g - np.maximum(r, b)) > np.maximum(14, 0.1 * g)

    en_plano = np.abs(res_base * base.normal[2]) <= espesores
    if exigir_cesped and (np.count_nonzero(en_plano & verde) < 40):
        clases[verde] = OBSTACULO
        return clases, None, diag

    cerca = en_plano & ~verde
    sin_verde = ~verde if verde.any() else slice(None)
    tramos = extender_relieve_2c(
        puntos[sin_verde], origen, base, cerca[sin_verde], espesores[sin_verde],
        tolerancia, pendiente, altura_camara, sigma_est, anterior=anterior,
    )
    piso = Superficie(base, tramos)
    residuo = puntos[:, 2] - piso.altura(puntos[:, :2]) if tramos else res_base
    diag['sigma_params'] = sigma_params
    diag['horizonte_seguro'] = horizonte
    diag['residuos'] = residuo.astype(np.float32)

    tol_pos = np.sqrt(max(0.025, tolerancia * 0.78) ** 2 + (2.0 * sigma_pts) ** 2)
    tol_pos = np.minimum(0.11, np.maximum(tol_pos, banda_base))
    tol_neg = np.maximum(0.070, 2.5 * sigma_pts)

    suelo = (np.abs(residuo) <= tol_pos) & ~verde

    # Prefiltro óptico anti flying-pixels sobre candidatos elevados.
    cand_sobre = (residuo > tol_pos) & (residuo <= 2.05) & ~verde
    cand_coherente = filtrar_coherencia_optica(puntos_cam, cand_sobre, puntos, origen)
    sobre_aislado = cand_sobre & ~cand_coherente

    # Detector de escalones coherentes (4-7 cm) por media celular en celdas de 12 cm.
    inversos = indices_xy(puntos[:, :2] - origen[:2], CELDA_ESCALON)
    n_cels = int(inversos.max()) + 1
    baja_banda = (~verde) & (~sobre_aislado) & (residuo >= -tol_neg) & (residuo <= 0.32)
    cnt_low = np.bincount(inversos[baja_banda], minlength=n_cels)
    sum_h = np.bincount(inversos[baja_banda], weights=residuo[baja_banda], minlength=n_cels)
    mean_h = np.divide(sum_h, cnt_low, out=np.zeros(n_cels), where=cnt_low > 0)

    # Estimar distancia representativa de cada celda para umbral estadístico de escalón.
    sum_r = np.bincount(inversos, weights=r_xy, minlength=n_cels)
    cnt_all = np.bincount(inversos, minlength=n_cels)
    r_cel = np.divide(sum_r, cnt_all, out=np.full(n_cels, 2.0), where=cnt_all > 0)
    sig_cel = _sigma_en_radio(sigma_params, r_cel)
    se_mean = sig_cel / np.sqrt(np.maximum(1, cnt_low))
    celda_escalon = (cnt_low >= 4) & (mean_h > np.maximum(0.030, 2.8 * se_mean))
    diag['celdas_escalon'] = int(np.count_nonzero(celda_escalon))

    # Coherencia por celda XY para obstáculos elevados y distinción reflejo vs foso.
    libres_cel = np.bincount(inversos[suelo], minlength=n_cels)
    votos_sobre = np.bincount(inversos[cand_coherente], minlength=n_cels)
    altos_cel = np.bincount(inversos[cand_coherente & (residuo >= 0.11)], minlength=n_cels)

    bajo_neg = (~verde) & (residuo < -tol_neg) & (residuo >= -1.2)
    votos_bajo = np.bincount(inversos[bajo_neg], minlength=n_cels)
    # Solo considerar foso/escalón descendente si la celda carece de suelo confirmado encima.
    celda_foso = (votos_bajo >= 3) & (libres_cel < 2)

    celda_ocupada = (
        ((votos_sobre >= 3) & (votos_sobre >= 0.22 * libres_cel))
        | (altos_cel >= 3)
        | celda_escalon
        | celda_foso
    )

    es_obst_alto = cand_coherente & celda_ocupada[inversos]
    es_obst_escalon = celda_escalon[inversos] & (residuo > 0.022) & ~verde & ~sobre_aislado
    es_obst_foso = bajo_neg & celda_foso[inversos]

    # Las celdas de suelo que contienen un obstáculo sólido elevado o un escalón no confirman piso encima.
    suelo &= ~((altos_cel >= 3)[inversos])
    suelo &= ~(celda_escalon[inversos] & (residuo > 0.022))

    clases[suelo] = SUELO
    clases[es_obst_alto | es_obst_escalon | es_obst_foso] = OBSTACULO
    clases[verde] = OBSTACULO
    clases[sobre_aislado] = DESCONOCIDO
    return clases, piso, diag
