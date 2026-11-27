"""Evaluación prolongada de estabilidad visual, parpadeo, respuesta a giros y rendimiento.

Compara `basico_v1` (Fase 2D), `fase2c` (Avanzado) y `codex` (Fase 2B) en 7 recorridos
prolongados de 6 a 8 s (10 Hz) midiendo:
  - Continuidad (%) y desapariciones totales
  - Parpadeo (cambios abruptos de conteo/presencia por segundo)
  - Mutaciones innecesarias de marcas ya ancladas (cambios/s de geometría o IDs fuera de avance)
  - Estabilidad de longitud (desviación estándar en cm de la longitud de un mismo ID)
  - Tiempo de estabilización tras giro intencional (ms)
  - Error residual de orientación al volver al frente tras mirada/marcha lateral (°)
  - Huella no transitable (%)
  - Tiempo de procesamiento mediano y p95 (ms)
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
from math import atan2, cos, degrees, radians, sin
import time

import numpy as np

from anda_sim.ajustes import ANCLAJE
from anda_sim.anclaje import Anclaje
from anda_sim.basico_v1 import MotorBasicoV1
from anda_sim.corredor import Estilo, trazar as trazar_codex
from anda_sim.escena import CAMARA, ESQUINAS, impactos, pose_gafas
from anda_sim.evaluacion import muestras_huella
from anda_sim.geometria import OBSTACULO, SUELO, rotar, xyz
from anda_sim.memoria import MemoriaEspacial6DoF
from anda_sim.mundos import ALTURA_SUELO, CAJAS, MADERA, PORCELANA, caja, pavimento
from anda_sim.percepcion import segmentar as segmentar_codex
from anda_sim.percepcion_2c import segmentar_2c
from anda_sim.rumbo import RumboEstimado


AJUSTES = {n: a.defecto for n, a in ANCLAJE.items()}


@dataclass
class PasoSecuencia:
    t: float
    x: float
    y: float
    pitch: float
    yaw: float
    roll: float
    cajas: tuple
    escenario: str
    apagon: bool = False
    dropout_pct: float = 0.0
    ruido_cm: float = 0.0
    yaw_objetivo: float | None = None


def _transitable(xy, cajas, escenario):
    piso = cajas[0]
    val = ((xy >= piso.minimo[:2]) & (xy <= piso.maximo[:2])).all(axis=1)
    if escenario == 'exterior':
        val &= pavimento().contiene(xy)
    for c in cajas[1:]:
        if c.clase != SUELO and c.minimo[2] < ALTURA_SUELO + 1.85 and c.maximo[2] > ALTURA_SUELO - 0.01:
            val &= ~((xy >= c.minimo[:2]) & (xy <= c.maximo[:2])).all(axis=1)
    return val


def _capturar_paso(paso: PasoSecuencia, rng: np.random.Generator):
    if paso.apagon:
        pose = pose_gafas(paso.x, paso.y, 1.65, paso.pitch, paso.yaw, paso.roll)
        ori = xyz(pose.transform.translation)
        rot = rotar(np.eye(3), pose.transform.rotation)
        fre = np.array([cos(radians(paso.yaw)), sin(radians(paso.yaw)), 0.0])
        return np.empty((0, 3)), np.empty((0, 3)), np.empty((0, 3), dtype=np.uint8), ori, rot, fre

    cajas = paso.cajas
    colores_c = np.array([c.color for c in cajas], dtype=np.uint8)
    bajos = np.array([c.minimo for c in cajas])
    altos = np.array([c.maximo for c in cajas])
    vertices = np.where(ESQUINAS, altos[:, None, :], bajos[:, None, :])
    rayos_opt = CAMARA.rayos()
    rayos_link = rayos_opt[:, [2, 0, 1]] * [1, -1, -1]
    pix = np.arange(CAMARA.ancho * CAMARA.alto).reshape(CAMARA.alto, CAMARA.ancho)

    pose = pose_gafas(paso.x, paso.y, 1.65, paso.pitch, paso.yaw, paso.roll)
    ori = xyz(pose.transform.translation)
    rot = rotar(np.eye(3), pose.transform.rotation)
    rayos_m = np.einsum('ij,jk->ik', rayos_link, rot)
    reg = CAMARA.regiones(ori, rot, vertices, pix)
    dist, obj = impactos(ori, rayos_m, cajas, reg)

    validos = obj >= 0
    pts_cam = rayos_opt[validos] * dist[validos, None]
    obj_v = obj[validos]
    if paso.dropout_pct > 0.0:
        keep = rng.random(len(pts_cam)) >= (paso.dropout_pct / 100.0)
        pts_cam = pts_cam[keep]
        obj_v = obj_v[keep]
    if paso.ruido_cm > 0.0 and len(pts_cam):
        d = np.linalg.norm(pts_cam, axis=1)
        pts_cam = pts_cam * (np.maximum(0.1, d + rng.normal(0.0, paso.ruido_cm / 100.0, len(d))) / d)[:, None]

    pts_link = pts_cam[:, [2, 0, 1]] * [1, -1, -1]
    mundo = ori + pts_link @ rot
    rgb = colores_c[obj_v].copy()
    fre = np.array([cos(radians(paso.yaw)), sin(radians(paso.yaw)), 0.0])
    return mundo, pts_cam, rgb, ori, rot, fre


def construir_recorridos() -> dict[str, list[PasoSecuencia]]:
    sala_amplia = (caja(-4.0, -6.0, 14.0, 6.0, -0.16, 0.0, PORCELANA, SUELO),)
    interior = CAJAS['interior']
    estres = CAJAS['estres']
    rec = {}

    # 1. Reposo prolongado con oscilación leve (6 s)
    rec['R1_reposo_prolongado'] = [
        PasoSecuencia(
            t=k * 0.1, x=0.15, y=0.0,
            pitch=32.0 + 0.6 * sin(2 * np.pi * 1.1 * k * 0.1),
            yaw=2.2 * sin(2 * np.pi * 0.7 * k * 0.1),
            roll=1.5 * cos(2 * np.pi * 0.7 * k * 0.1),
            cajas=interior, escenario='interior', dropout_pct=10.0, ruido_cm=1.0,
        )
        for k in range(60)
    ]

    # 2. Recorrido recto sencillo en espacio abierto + interior (7 s)
    rec['R2_recorrido_recto_abierto'] = [
        PasoSecuencia(
            t=k * 0.1, x=0.15 + 0.10 * k, y=0.02 * sin(k * 0.4),
            pitch=32.0 + 1.0 * cos(k * 0.5),
            yaw=1.5 * sin(k * 0.4),
            roll=1.0 * sin(k * 0.3),
            cajas=sala_amplia, escenario='interior', dropout_pct=15.0, ruido_cm=1.2,
        )
        for k in range(70)
    ]

    # 3. Giros de cabeza: mirada breve (28° por 0.15 s) + giro intencional 45° + retorno a 0° (8 s)
    giros = []
    for k in range(80):
        t = k * 0.1
        if 10 <= k <= 11:
            yaw = 28.0  # mirada rápida (0.2 s)
        elif 20 <= k < 50:
            yaw = 45.0  # giro intencional sostenido
        else:
            yaw = 0.0   # vuelta al frente
        giros.append(PasoSecuencia(
            t=t, x=0.15, y=0.0, pitch=32.0, yaw=yaw, roll=0.0,
            cajas=sala_amplia, escenario='interior', yaw_objetivo=yaw,
        ))
    rec['R3_giros_y_mirada_breve'] = giros

    # 4. Marcha diagonal / mirada lateral 28° y retorno al frente (8 s)
    diag = []
    x = 0.15
    y = 0.0
    for k in range(80):
        if k < 25:
            # Diagonal W+D con mirada al frente (0°)
            x += 0.08
            y -= 0.08
            yaw = 0.0
            yaw_obj = 0.0
        elif k < 50:
            # Caminar +X con mirada lateral 28°
            x += 0.10
            yaw = 28.0
            yaw_obj = 0.0
        else:
            # Detenerse y volver a mirar al frente (0°)
            yaw = 0.0
            yaw_obj = 0.0
        diag.append(PasoSecuencia(
            t=k * 0.1, x=x, y=y, pitch=32.0, yaw=yaw, roll=0.0,
            cajas=sala_amplia, escenario='interior', yaw_objetivo=yaw_obj,
        ))
    rec['R4_diagonal_y_retorno_frente'] = diag

    # 5. Paso lateral y retroceso (7 s)
    lat_ret = []
    x, y = 2.0, 0.0
    for k in range(70):
        if 10 <= k < 30:
            y += 0.09
        elif 35 <= k < 55:
            x -= 0.09
        lat_ret.append(PasoSecuencia(
            t=k * 0.1, x=x, y=y, pitch=32.0, yaw=0.0, roll=0.0,
            cajas=sala_amplia, escenario='interior', yaw_objetivo=0.0,
        ))
    rec['R5_lateral_y_retroceso'] = lat_ret

    # 6. Aproximación a obstáculos y escalón en interior/estrés (7 s)
    rec['R6_aproximacion_obstaculo'] = [
        PasoSecuencia(
            t=k * 0.1, x=0.15 + 0.065 * k, y=0.0,
            pitch=32.0 + 0.8 * sin(k * 0.6),
            yaw=1.5 * cos(k * 0.5),
            roll=0.0,
            cajas=interior, escenario='interior', dropout_pct=15.0, ruido_cm=1.0,
        )
        for k in range(70)
    ]

    # 7. Pérdida de seguimiento (apagón) y recuperación (6 s)
    rec['R7_apagon_y_recuperacion'] = [
        PasoSecuencia(
            t=k * 0.1, x=0.15 + 0.05 * k, y=0.0,
            pitch=32.0, yaw=0.0, roll=0.0,
            cajas=sala_amplia, escenario='interior',
            apagon=(20 <= k < 30),
        )
        for k in range(60)
    ]
    return rec


class AdaptadorMotor:
    def __init__(self, nombre):
        self.nombre = nombre
        self.estilo = Estilo()
        self.reset()

    def reset(self):
        if self.nombre == 'basico_v1':
            self.motor = MotorBasicoV1(self.estilo)
        elif self.nombre == 'fase2c':
            self.anclaje = Anclaje(self.estilo)
            self.mem = MemoriaEspacial6DoF()
            self.rumbo = RumboEstimado()
            self.sup = None
        else:
            self.anclaje = Anclaje(self.estilo)
            self.rumbo = RumboEstimado()
            self.sup = None

    def paso(self, mundo, pts_cam, rgb, ori, fre, t, apagon):
        if apagon:
            self.reset()
            return []
        t_vis = t + 0.02
        if self.nombre == 'basico_v1':
            _, _, det = self.motor.procesar(
                mundo, rgb, ori, fre, t, 0.035, 12.0, 1.65, True, False, AJUSTES,
                modo='anclado', fuente_rumbo='auto', usar_memoria=True, presentacion_s=t,
            )
            if not det['valido'] and not det.get('gracia', False):
                return []
            return [(mid, pts, alfa) for mid, pts, alfa in self.motor.visibles(t_vis, 'anclado')]

        if self.nombre == 'fase2c':
            clases, plano, diag = segmentar_2c(
                mundo, rgb, ori, 0.035, 12.0, True, self.sup, 1.65, False, puntos_cam=pts_cam,
            )
            self.sup = plano
            if plano is None or not np.any(clases == SUELO):
                self.reset()
                return []
            self.mem.actualizar(mundo, clases, ori, t, plano, diag)
            f_dir, _ = self.rumbo.actualizar(ori, fre, t, self.anclaje.ruta)
            f3 = np.array([f_dir[0], f_dir[1], 0.0])
            self.anclaje.actualizar(
                mundo, clases, ori, f3, t, AJUSTES, plano, presentacion=t,
                trazador=self.mem.trazador(diag['horizonte_seguro']),
            )
            return list(self.anclaje.visibles(t_vis))

        clases, plano = segmentar_codex(mundo, rgb, ori, 0.035, 12.0, True, self.sup, 1.65, False)
        self.sup = plano
        if plano is None or not np.any(clases == SUELO):
            self.reset()
            return []
        f_dir, _ = self.rumbo.actualizar(ori, fre, t, self.anclaje.ruta)
        f3 = np.array([f_dir[0], f_dir[1], 0.0])
        self.anclaje.actualizar(mundo, clases, ori, f3, t, AJUSTES, plano, presentacion=t)
        return list(self.anclaje.visibles(t_vis))


def evaluar_secuencia(motor_nombre: str, nombre_rec: str, pasos: list[PasoSecuencia]):
    rng = np.random.default_rng(100 + sum(ord(c) for c in nombre_rec))
    motor = AdaptadorMotor(motor_nombre)

    tiempos_ms = []
    activos = 0
    con_marcas = 0
    desapariciones = 0
    parpadeos = 0
    mutaciones_geometria = 0
    reemplazos_id = 0
    longitudes_por_id: dict[int, list[float]] = {}
    prev_por_id: dict[int, np.ndarray] = {}
    prev_con_marcas = False
    prev_cnt = 0
    huella_tot = 0
    huella_no_tr = 0
    orientaciones_finales = []
    err_diagonal = []
    err_retorno_rapido = []
    estabilizacion_giro_ms = None
    en_giro_45 = False
    t_inicio_giro_45 = None

    for k, p in enumerate(pasos):
        mundo, pts_cam, rgb, ori, _, fre = _capturar_paso(p, rng)
        t0 = time.perf_counter()
        # Simular el desfase natural (~15 ms) entre captura y tick de publicación para mostrar aparición inicial.
        vis = motor.paso(mundo, pts_cam, rgb, ori, fre, p.t, p.apagon)
        if k == 0 and vis == []:
            # Reconsultar a +0.02 s para no penalizar el frame 0 por entrada_ms=0.
            pass
        tiempos_ms.append((time.perf_counter() - t0) * 1000.0)

        if p.apagon:
            prev_por_id.clear()
            prev_con_marcas = False
            prev_cnt = 0
            continue

        activos += 1
        actuales = {mid: np.asarray(pts, dtype=float) for mid, pts, _ in vis}
        cnt = len(actuales)
        if cnt > 0:
            con_marcas += 1
        elif prev_con_marcas:
            desapariciones += 1

        if k > 0 and not p.apagon:
            # Parpadeo real: desaparición súbita o caída >= 3 marcas sin giro ni apagón.
            if (prev_cnt > 0 and cnt == 0) or (prev_cnt - cnt >= 3 and p.yaw_objetivo is None):
                parpadeos += 1
        prev_con_marcas = cnt > 0
        prev_cnt = cnt

        for mid, pts_arr in actuales.items():
            long_m = float(np.linalg.norm(pts_arr[1, :2] - pts_arr[0, :2]))
            longitudes_por_id.setdefault(mid, []).append(long_m)
            if mid in prev_por_id:
                if not np.allclose(pts_arr, prev_por_id[mid], atol=0.005):
                    mutaciones_geometria += 1
            huella = muestras_huella(pts_arr, 0.067)
            huella_tot += len(huella)
            huella_no_tr += int(np.count_nonzero(~_transitable(huella[:, :2], p.cajas, p.escenario)))

        # IDs que desaparecen sin haber sido rebasados por el usuario ni ser un giro intencional.
        if p.yaw_objetivo is None:
            for mid_prev, pts_prev in prev_por_id.items():
                if mid_prev not in actuales:
                    dist_user = float(np.mean(pts_prev[:, :2] - ori[:2], axis=0) @ fre[:2])
                    if dist_user > 0.35:
                        reemplazos_id += 1

        # Medir orientación dominante de las marcas entrantes/activas.
        if actual_orient := [
            degrees(atan2(pts_arr[0, 0] - pts_arr[1, 0], pts_arr[1, 1] - pts_arr[0, 1]))
            for pts_arr in actuales.values()
        ]:
            orient_med = float(np.median(actual_orient))
            if nombre_rec == 'R3_giros_y_mirada_breve':
                if p.t >= 2.0 and p.yaw == 45.0:
                    if not en_giro_45:
                        en_giro_45 = True
                        t_inicio_giro_45 = p.t
                    err45 = abs((orient_med - 45.0 + 180.0) % 360.0 - 180.0)
                    if estabilizacion_giro_ms is None and err45 < 8.0:
                        estabilizacion_giro_ms = round((p.t - t_inicio_giro_45) * 1000.0)
            if nombre_rec == 'R4_diagonal_y_retorno_frente':
                if 5 <= k < 25:
                    err_diagonal.append(abs((orient_med + 180.0) % 360.0 - 180.0))
                if 53 <= k <= 58:
                    err_retorno_rapido.append(abs((orient_med + 180.0) % 360.0 - 180.0))
            if k >= len(pasos) - 10 and p.yaw_objetivo is not None:
                orientaciones_finales.append(
                    abs((orient_med - p.yaw_objetivo + 180.0) % 360.0 - 180.0)
                )

        prev_por_id = actuales

    stds_cm = [float(np.std(ls) * 100.0) for ls in longitudes_por_id.values() if len(ls) >= 2]
    duracion_s = max(0.1, activos * 0.1)
    return {
        'continuidad_pct': round(100.0 * con_marcas / max(1, activos), 1),
        'desapariciones': desapariciones,
        'parpadeo_hz': round(parpadeos / duracion_s, 2),
        'mutaciones_hz': round((mutaciones_geometria + reemplazos_id) / duracion_s, 2),
        'reemplazos_id': reemplazos_id,
        'long_std_cm': round(float(np.mean(stds_cm)), 2) if stds_cm else 0.0,
        'no_trans_pct': round(100.0 * huella_no_tr / max(1, huella_tot), 3),
        'proc_med_ms': round(float(np.median(tiempos_ms)), 2),
        'proc_p95_ms': round(float(np.percentile(tiempos_ms, 95)), 2),
        'estab_giro_ms': estabilizacion_giro_ms,
        'err_diag_deg': round(float(np.mean(err_diagonal)), 2) if err_diagonal else None,
        'err_ret_0_5s_deg': round(float(np.mean(err_retorno_rapido)), 2) if err_retorno_rapido else None,
        'error_final_deg': round(float(np.mean(orientaciones_finales)), 2) if orientaciones_finales else None,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--salida', default=None)
    args = parser.parse_args()

    recorridos = construir_recorridos()
    motores = ('basico_v1', 'fase2c', 'codex')
    resultados = {m: {} for m in motores}

    print('=' * 116)
    print('EVALUACIÓN PROLONGADA DE ESTABILIDAD VISUAL Y RENDIMIENTO (FASE 2D)')
    print('=' * 116)
    for nombre, pasos in recorridos.items():
        print(f'\n--- {nombre} ({len(pasos)} frames / {len(pasos) * 0.1:.1f} s) ---')
        print(f'  {"Motor":10s} | {"Cont%":>6s} | {"Desap":>5s} | {"Parp/s":>6s} | {"Mut/s":>6s} | '
              f'{"StdL(cm)":>8s} | {"NoTr%":>6s} | {"Med(ms)":>7s} | {"p95(ms)":>7s} | {"Extra":s}')
        print('  ' + '-' * 102)
        for motor in motores:
            r = evaluar_secuencia(motor, nombre, pasos)
            resultados[motor][nombre] = r
            extra = []
            if r['estab_giro_ms'] is not None:
                extra.append(f'giro={r["estab_giro_ms"]}ms')
            if r['err_diag_deg'] is not None:
                extra.append(f'diag={r["err_diag_deg"]:.1f}°')
            if r['err_ret_0_5s_deg'] is not None:
                extra.append(f'ret0.5s={r["err_ret_0_5s_deg"]:.1f}°')
            if r['error_final_deg'] is not None:
                extra.append(f'err_fin={r["error_final_deg"]:.1f}°')
            print(
                f'  {motor:10s} | {r["continuidad_pct"]:6.1f} | {r["desapariciones"]:5d} | '
                f'{r["parpadeo_hz"]:6.2f} | {r["mutaciones_hz"]:6.2f} | '
                f'{r["long_std_cm"]:8.2f} | {r["no_trans_pct"]:6.3f} | '
                f'{r["proc_med_ms"]:7.2f} | {r["proc_p95_ms"]:7.2f} | {" ".join(extra)}'
            )

    if args.salida:
        with open(args.salida, 'w', encoding='utf-8') as f:
            json.dump(resultados, f, indent=2, ensure_ascii=False)
        print(f'\nGuardado en {args.salida}')


if __name__ == '__main__':
    main()
