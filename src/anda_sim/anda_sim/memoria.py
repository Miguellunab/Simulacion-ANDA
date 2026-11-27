"""Memoria espacial local 6DoF en `odom` y trazador adaptativo de corredor (Fase 2C)."""

from __future__ import annotations

from math import exp, floor, hypot

import numpy as np

from .corredor import Estilo, tramos
from .geometria import DESCONOCIDO, OBSTACULO, SUELO


RES_2C = 0.12
TAM_MEM = 112
FILAS_2C = 43
COLS_2C = 54
EJE_2C = COLS_2C // 2
MAX_MARCA_HORIZONTE = 5.0


def _desplazar_2d(arr, dx, dy, valor_relleno):
    """Desplaza un arreglo 2D entero `dx, dy` celdas rellenando el borde nuevo."""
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
    norma = float(np.linalg.norm(frente[:2]))
    if norma < 1e-6:
        return None, None
    avance = frente[:2] / norma
    lateral = np.array([-avance[1], avance[0]])
    return avance, lateral


def _vecindad_bloqueo(bloqueadas):
    """Calcula presencia de obstáculos en radios 1 (3x3) y 2 (5x5) con sumas separables."""
    p2 = np.pad(bloqueadas.astype(np.int16), 2)
    h3 = p2[:, :-4] + p2[:, 1:-3] + p2[:, 2:-2] + p2[:, 3:-1] + p2[:, 4:]
    s5 = h3[:-4, :] + h3[1:-3, :] + h3[2:-2, :] + h3[3:-1, :] + h3[4:, :]
    p1 = p2[1:-1, 1:-1]
    h1 = p1[:, :-2] + p1[:, 1:-1] + p1[:, 2:]
    s3 = h1[:-2, :] + h1[1:-1, :] + h1[2:, :]
    return s3 > 0, s5 > 0


def _elegir_trayecto_2c(libres, bloqueadas, alturas, comienzo, horizonte):
    """Busca por programación dinámica el corredor continuo más seguro y adaptable."""
    centro_fila, centro_lateral = comienzo / RES_2C + [0.0, float(EJE_2C)]
    cerca_3x3, cerca_5x5 = _vecindad_bloqueo(bloqueadas)

    # Mínimo 3 celdas contiguas libres (36 cm) y sin obstáculos inmediatos en su ancho.
    pad_l = np.pad(libres, ((0, 0), (1, 1)))
    pad_b = np.pad(bloqueadas, ((0, 0), (1, 1)))
    ancho_libre = np.lib.stride_tricks.sliding_window_view(pad_l, 3, axis=1).all(axis=2)
    sin_obst_3 = ~np.lib.stride_tricks.sliding_window_view(pad_b, 3, axis=1).any(axis=2)
    centros = ancho_libre & sin_obst_3

    saltos = np.abs(np.diff(alturas, axis=1)) > 0.055
    centros[:, 1:-1] &= ~(saltos[:, :-1] | saltos[:, 1:])

    max_fila = min(FILAS_2C, int(horizonte / RES_2C + 0.5) + 1)
    columnas = np.arange(COLS_2C)
    penal_obst = np.where(cerca_3x3, 0.35, np.where(cerca_5x5, 0.14, 0.0))

    costes = np.full(COLS_2C, np.inf)
    padres = np.full((FILAS_2C, COLS_2C), -1, dtype=int)
    ultima = fin = None
    huecos_seguidos = 0
    fila_inicio = max(0, int(centro_fila))

    for fila in range(fila_inicio, max_fila):
        if ultima is None:
            proximos = np.abs(columnas + 0.5 - centro_lateral) <= 2.3
            cand = centros[fila] & proximos
            costes = np.where(cand, np.abs(columnas + 0.5 - centro_lateral) + penal_obst[fila],
                              np.inf)
            if not np.isfinite(costes).any():
                centrales = np.abs(columnas + 0.5 - centro_lateral) <= 1.2
                if bloqueadas[fila, centrales].any() or fila - centro_fila > 22:
                    break
                continue
            ultima, fin = fila, int(costes.argmin())
            huecos_seguidos = 0
            continue

        relleno = np.pad(costes, 1, constant_values=np.inf)
        opciones = np.stack((relleno[1:-1], relleno[:-2] + 0.55, relleno[2:] + 0.55))
        previa = np.pad(alturas[fila - 1], 1, constant_values=np.inf)
        alturas_prev = np.stack((previa[1:-1], previa[:-2], previa[2:]))
        salto_max = 0.055 if huecos_seguidos == 0 else 0.075
        opciones[np.abs(alturas_prev - alturas[fila]) > salto_max] = np.inf

        elegido = opciones.argmin(axis=0)
        padres[fila] = columnas + np.array([0, -1, 1])[elegido]
        preferencia = 0.06 * np.abs(columnas + 0.5 - centro_lateral) + penal_obst[fila]
        nuevos_costes = np.where(centros[fila], opciones[elegido, columnas] + preferencia, np.inf)
        if np.isfinite(nuevos_costes).any():
            costes = nuevos_costes
            ultima, fin = fila, int(costes.argmin())
            huecos_seguidos = 0
            continue

        # Puente de 1 sola fila (12 cm) ante dropout puntual, solo si no hay obstáculos en el camino.
        c0 = max(0, fin - 2)
        c1 = min(COLS_2C, fin + 3)
        if huecos_seguidos == 0 and not bloqueadas[fila, c0:c1].any():
            huecos_seguidos = 1
            # Propagar el coste al borde siguiente manteniendo la última columna conocida.
            costes = np.where(np.isfinite(costes), costes + 0.45, np.inf)
            padres[fila, fin] = fin
            alturas[fila, fin] = alturas[fila - 1, fin]
            continue
        break

    if ultima is None:
        return []
    camino = []
    cur = fin
    for fila in range(ultima, fila_inicio - 1, -1):
        if centros[fila, cur]:
            camino.append((fila, cur))
        cur = padres[fila, cur]
        if cur < 0:
            break
    return camino[::-1]


def extraer_corredor_2c(libres, bloqueadas, alturas, origen, avance, lateral, estilo,
                        superficie, inicio, horizonte=MAX_MARCA_HORIZONTE, ruta=None):
    """Extrae marcas transversales adaptativas desde una rejilla local de 12 cm."""
    inicio_local = (inicio[:2] - origen[:2]) @ np.column_stack((avance, lateral))
    camino = _elegir_trayecto_2c(libres, bloqueadas, alturas, inicio_local, horizonte)
    if len(camino) < 4:
        return []
    if ruta is not None:
        ruta.extend(
            origen[:2] + (fila + 0.5) * RES_2C * avance + (col + 0.5 - EJE_2C) * RES_2C * lateral
            for fila, col in camino
        )

    distancias = np.arange(estilo.separacion - RES_2C / 2, min(horizonte, FILAS_2C * RES_2C),
                           estilo.separacion)
    filas = {int(d / RES_2C + 1e-8): d for d in distancias if d > inicio_local[0]}
    extremos = []
    margen = estilo.margen + 0.045
    for fila, columna in camino:
        distancia = filas.get(fila)
        if distancia is None or len(extremos) >= 2 * estilo.cantidad:
            continue
        offset = distancia - fila * RES_2C
        seguras = (libres[fila] & ~bloqueadas[fila]).copy()
        if offset < margen and fila > 0:
            seguras &= ~bloqueadas[fila - 1]
            if offset < estilo.margen:
                seguras &= libres[fila - 1]
        if RES_2C - offset < margen and fila + 1 < FILAS_2C:
            seguras &= ~bloqueadas[fila + 1]
            if RES_2C - offset < estilo.margen:
                seguras &= libres[fila + 1]

        tramo = next(((a, b) for a, b in tramos(seguras) if a <= columna < b), None)
        if tramo is None:
            continue
        bajo, alto = tramo
        saltos = np.flatnonzero(np.abs(np.diff(alturas[fila, bajo:alto])) > 0.055) + bajo + 1
        bajo = max((c for c in saltos if c <= columna), default=bajo)
        alto = min((c for c in saltos if c > columna), default=alto)

        mitad = min(estilo.longitud / 2, 0.74 + 0.40 * distancia)
        medio = (columna + 0.5 - EJE_2C) * RES_2C
        margen_bajo = margen + (0.040 if bajo > 0 and bloqueadas[fila, bajo - 1] else 0.0)
        margen_alto = margen + (0.040 if alto < COLS_2C and bloqueadas[fila, alto] else 0.0)
        a = max((bajo - EJE_2C) * RES_2C + margen_bajo, medio - mitad)
        b = min((alto - EJE_2C) * RES_2C - margen_alto, medio + mitad)
        if b - a < 0.14:
            continue
        xy = origen[:2] + distancia * avance + np.array([a, b])[:, None] * lateral
        z_vals = superficie.altura(xy) if superficie is not None else np.array([
            float(alturas[fila, int(np.clip(columna, 0, COLS_2C - 1))])] * 2)
        extremos.extend((*punto, float(z)) for punto, z in zip(xy, z_vals))
    return extremos


def _rejilla_instantanea(puntos, clases, origen, avance, lateral):
    """Proyecta el fotograma actual a la rejilla local de 12 cm sin aliasing de rotación."""
    local = np.einsum('ij,jk->ik', puntos[:, :2] - origen[:2], np.stack((avance, lateral), axis=1))
    celdas = np.floor(local / RES_2C).astype(int) + [0, EJE_2C]
    dentro = ((celdas >= 0) & (celdas < [FILAS_2C, COLS_2C])).all(axis=1)
    indices = celdas[:, 0] * COLS_2C + celdas[:, 1]
    suelo = dentro & (clases == SUELO)
    obst = dentro & (clases != SUELO) & (clases != DESCONOCIDO)

    c_ok = np.bincount(indices[suelo], minlength=FILAS_2C * COLS_2C).reshape(FILAS_2C, COLS_2C)
    c_bad = np.bincount(indices[obst], minlength=FILAS_2C * COLS_2C).reshape(FILAS_2C, COLS_2C)
    bloqueadas = c_bad > 0
    libres = (c_ok >= 2) & ~bloqueadas
    vecinas = np.pad(libres, ((1, 1), (0, 0)))
    libres |= (c_ok == 1) & ~bloqueadas & vecinas[:-2] & vecinas[2:]
    return libres, bloqueadas, c_ok, c_bad


def _alturas_locales(origen, avance, lateral, superficie):
    x, y = np.indices((FILAS_2C, COLS_2C))
    xy = origen[:2] + (x[..., None] + 0.5) * RES_2C * avance
    xy += (y[..., None] + 0.5 - EJE_2C) * RES_2C * lateral
    return superficie.altura(xy)


def trazar_sin_memoria_2c(puntos, clases, origen, frente, estilo=Estilo(), plano=None,
                          inicio=None, ruta=None, horizonte=MAX_MARCA_HORIZONTE):
    """Trazador Fase 2C de un solo fotograma (ablación sin memoria espacial 6DoF)."""
    avance, lateral = _ejes_locales(frente)
    if avance is None or plano is None or np.count_nonzero(clases == SUELO) < 12:
        return []
    libres, bloqueadas, _, _ = _rejilla_instantanea(puntos, clases, origen, avance, lateral)
    alturas = _alturas_locales(origen, avance, lateral, plano)
    return extraer_corredor_2c(
        libres, bloqueadas, alturas, origen, avance, lateral, estilo, plano,
        origen if inicio is None else inicio, horizonte, ruta,
    )


class MemoriaEspacial6DoF:
    """Rejilla temporal rodante en `odom` con decaimiento, TTL y control de deriva."""

    def __init__(self, res=RES_2C, tamano=TAM_MEM):
        self.res = res
        self.tamano = tamano
        eje = (np.arange(tamano) + 0.5) * res
        self._gx_off = eje[:, None]
        self._gy_off = eje[None, :]
        self._rr = (np.arange(FILAS_2C) + 0.5) * res
        self._cc = (np.arange(COLS_2C) - EJE_2C + 0.5) * res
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
        self.z_local = np.full((n, n), np.nan, dtype=np.float32)
        self.z_t = np.full((n, n), -1e9, dtype=np.float64)
        self.last_t = None
        self.last_origen = None
        self.last_z_suelo = None
        self.ultimo_horizonte = MAX_MARCA_HORIZONTE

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
            (self.z_local, np.nan),
            (self.z_t, -1e9),
        ):
            _desplazar_2d(arr, dx, dy, val)
        self.ox_idx, self.oy_idx = nuevo_ox, nuevo_oy

    def celdas_activas(self):
        return int(np.count_nonzero(self.hits >= 0.4))

    def actualizar(self, puntos, clases, origen, sello, superficie, diagnostico=None):
        """Integra la observación actual en la memoria 6DoF con resguardo de deriva y TTL."""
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

        # Decaimiento asimétrico acoplado a tiempo y distancia recorrida (reduce deriva acumulada).
        decay_free = exp(-dt / 0.65) * exp(-ds / 1.8)
        decay_occ = exp(-dt / 0.90) * exp(-ds / 2.2)
        es_free_mem = self.log_odds < 0.0
        self.log_odds[es_free_mem] *= decay_free
        self.log_odds[~es_free_mem] *= decay_occ
        self.hits *= exp(-dt / 0.85)

        # Caducidad dura TTL: ninguna celda vieja sobrevive sin revalidación.
        exp_free = (self.log_odds < 0.0) & ((sello - self.last_free_t) > 0.90)
        exp_occ = (self.log_odds > 0.0) & ((sello - self.last_occ_t) > 1.15)
        self.log_odds[exp_free | exp_occ] = 0.0
        self.hits[exp_free | exp_occ] = 0.0
        exp_z = np.isfinite(self.z_local) & ((sello - self.z_t) > 1.15)
        self.z_local[exp_z] = np.nan

        ix = np.floor(puntos[:, 0] / self.res).astype(np.int32) - self.ox_idx
        iy = np.floor(puntos[:, 1] / self.res).astype(np.int32) - self.oy_idx
        dentro = (ix >= 0) & (ix < self.tamano) & (iy >= 0) & (iy < self.tamano)
        flat = ix * self.tamano + iy
        n2 = self.tamano * self.tamano

        suelo = dentro & (clases == SUELO)
        obst = dentro & (clases != SUELO) & (clases != DESCONOCIDO)
        c_ok = np.bincount(flat[suelo], minlength=n2).reshape(self.tamano, self.tamano)
        c_bad = np.bincount(flat[obst], minlength=n2).reshape(self.tamano, self.tamano)
        s_z = np.bincount(flat[suelo], weights=puntos[suelo, 2], minlength=n2).reshape(
            self.tamano, self.tamano)

        tot = c_ok + c_bad
        frac_bad = c_bad / np.maximum(1, tot)
        occ_hit = ((c_bad >= 3) & (frac_bad >= 0.16)) | ((c_bad >= 5) & (frac_bad >= 0.09))
        free_hit = (c_ok >= 2) & ~occ_hit

        # Monitor de autoconsistencia frente a deriva 6DoF y saltos de plano.
        z_suelo_actual = float(superficie.altura(origen[:2]))
        salto_plano = (
            self.last_z_suelo is not None and abs(z_suelo_actual - self.last_z_suelo) > 0.06
        )
        activas_prev = self.hits >= 0.4
        solape = int(np.count_nonzero((occ_hit | free_hit) & activas_prev))
        conflictos = int(np.count_nonzero(
            (occ_hit & (self.log_odds < -0.5)) | (free_hit & (self.log_odds > 0.5))
        ))
        if salto_plano or (solape >= 8 and conflictos / solape > 0.16):
            self.log_odds *= 0.20
            self.hits *= 0.35

        gx = self.ox_idx * self.res + self._gx_off
        gy = self.oy_idx * self.res + self._gy_off
        d_cel = np.hypot(gx - origen[0], gy - origen[1])

        w_free = 1.0 / (1.0 + (d_cel / 2.5) ** 2)
        lo_min = -0.95 - 2.05 * w_free
        delta_free = 1.15 * np.maximum(0.35, w_free)

        # Limpieza acelerada cuando un obstáculo móvil se retira y deja suelo limpio.
        despeje_movil = free_hit & (c_ok >= 3) & (c_bad == 0) & (d_cel <= 3.5) & (self.log_odds > 0.0)
        self.log_odds[despeje_movil] = np.maximum(
            lo_min[despeje_movil], self.log_odds[despeje_movil] - 1.55
        )
        libre_puro = free_hit & ~despeje_movil
        self.log_odds[libre_puro] = np.maximum(
            lo_min[libre_puro], self.log_odds[libre_puro] - delta_free[libre_puro]
        )
        self.last_free_t[free_hit] = sello

        # Anulación inmediata (safety-first override) ante obstáculo en distancia cercana/media.
        cerca_occ = occ_hit & (d_cel <= 3.8)
        lejos_occ = occ_hit & (d_cel > 3.8)
        self.log_odds[cerca_occ] = np.minimum(3.0, np.maximum(1.4, self.log_odds[cerca_occ] + 2.4))
        self.log_odds[lejos_occ] = np.minimum(3.0, self.log_odds[lejos_occ] + 2.0)
        self.last_occ_t[occ_hit] = sello

        self.hits[occ_hit | free_hit] = np.minimum(8.0, self.hits[occ_hit | free_hit] + 1.0)

        upd_z = free_hit & (c_ok >= 2)
        z_obs = np.divide(s_z, c_ok, out=np.zeros_like(s_z), where=c_ok > 0)
        prev_z = self.z_local[upd_z]
        self.z_local[upd_z] = np.where(np.isfinite(prev_z), 0.55 * prev_z + 0.45 * z_obs[upd_z],
                                       z_obs[upd_z])
        self.z_t[upd_z] = sello

        self.last_t = sello
        self.last_origen = origen[:2].copy()
        self.last_z_suelo = z_suelo_actual
        if diagnostico is not None:
            self.ultimo_horizonte = float(diagnostico.get('horizonte_seguro', MAX_MARCA_HORIZONTE))

    def muestrear_local(self, origen, avance, lateral):
        wx = origen[0] + self._r_g * avance[0] + self._c_g * lateral[0]
        wy = origen[1] + self._r_g * avance[1] + self._c_g * lateral[1]
        mix = np.floor(wx / self.res).astype(np.int32) - self.ox_idx
        miy = np.floor(wy / self.res).astype(np.int32) - self.oy_idx
        valido = (mix >= 0) & (mix < self.tamano) & (miy >= 0) & (miy < self.tamano)

        lo = np.zeros((FILAS_2C, COLS_2C), dtype=np.float32)
        hi = np.zeros((FILAS_2C, COLS_2C), dtype=np.float32)
        z_mem = np.full((FILAS_2C, COLS_2C), np.nan, dtype=np.float32)
        lo[valido] = self.log_odds[mix[valido], miy[valido]]
        hi[valido] = self.hits[mix[valido], miy[valido]]
        z_mem[valido] = self.z_local[mix[valido], miy[valido]]
        return lo, hi, z_mem

    def trazar(self, puntos, clases, origen, frente, estilo=Estilo(), plano=None,
               inicio=None, ruta=None, horizonte=None):
        """Combina la rejilla local del fotograma con la memoria espacial 6DoF."""
        avance, lateral = _ejes_locales(frente)
        if avance is None or plano is None or np.count_nonzero(clases == SUELO) < 12:
            return []
        libres_ahora, bloq_ahora, c_ok, c_bad = _rejilla_instantanea(
            puntos, clases, origen, avance, lateral
        )
        alturas = _alturas_locales(origen, avance, lateral, plano)
        if self.ox_idx is None:
            libres = libres_ahora
            bloqueadas = bloq_ahora
        else:
            lo_mem, hi_mem, z_mem = self.muestrear_local(origen, avance, lateral)
            mem_valida = hi_mem >= 0.4
            bloq_mem = mem_valida & (lo_mem > 0.30)
            libre_mem = mem_valida & (lo_mem < -0.45) & ~bloq_mem

            observado_ahora = libres_ahora | bloq_ahora
            bloqueadas = bloq_ahora | (~observado_ahora & bloq_mem)
            libres = (libres_ahora & ~bloqueadas) | (~observado_ahora & libre_mem & ~bloqueadas)

            # En zonas no observadas actualmente, usar altura local recordada si existe.
            usar_z_mem = (~observado_ahora) & np.isfinite(z_mem)
            alturas = np.where(usar_z_mem, z_mem, alturas)

        lim_h = self.ultimo_horizonte if horizonte is None else horizonte
        return extraer_corredor_2c(
            libres, bloqueadas, alturas, origen, avance, lateral, estilo, plano,
            origen if inicio is None else inicio, lim_h, ruta,
        )

    def trazador(self, horizonte=None):
        """Devuelve una función compatible con la firma de `corredor.trazar()`."""
        def _fn(puntos, clases, origen, frente, estilo=Estilo(), plano=None,
                inicio=None, ruta=None):
            return self.trazar(puntos, clases, origen, frente, estilo, plano,
                               inicio, ruta, horizonte=horizonte)
        return _fn
