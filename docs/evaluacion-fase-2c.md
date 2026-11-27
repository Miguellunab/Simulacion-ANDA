# Evaluación de ANDA · Fase 2C (`antigravity/anda-fase-2c`)

La **fase 2C** parte exactamente del commit `bbd85c3` de la rama `codex/anda-fase-2` e integra las mejores propiedades geométricas de los prototipos experimentales **M2** y **M6** dentro de la arquitectura ROS 2 construida por Codex en la fase 2B, conservando su sistema de anclaje, sincronización `POSE_CAPTURA`/TF, estimación de rumbo, oclusión por profundidad, controles en Qt y métricas.

## 1. Repetir las pruebas y comparativas

Todas las pruebas se ejecutan dentro del contenedor `ros-jazzy` desde el worktree de la rama `antigravity/anda-fase-2c`:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select anda_sim
source install/setup.bash

# 1) Pruebas unitarias e integración (31 pruebas: 23 de fase 2B + 8 nuevas de fase 2C)
pytest -v -p no:cacheprovider src/anda_sim/test/test_*.py

# 2) Benchmark determinista reproducible (18 escenarios x 3 motores)
python3 src/anda_sim/test/benchmark_fase2c.py
```

Para la matriz comparativa en vivo sobre ROS 2 (`suelo.launch.py`, con Qt cerrado):

```bash
# Terminal 1
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch anda_sim suelo.launch.py rviz:=false dominio_ros:=56

# Terminal 2
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ROS_DOMAIN_ID=56 python3 src/anda_sim/test/evaluar_fase2.py --perceptor ambos
ROS_DOMAIN_ID=56 python3 src/anda_sim/test/evaluar_fase2.py --perceptor fase2c --sin-memoria \
  --casos laboratorio_marcha laboratorio_mirada_lateral laboratorio_ruido laboratorio_patas \
          sensor_combinado sensor_combinado_dinamico pose_con_deriva seguimiento_intermitente
```

---

## 2. Benchmark determinista reproducible (18 escenarios)

El script [benchmark_fase2c.py](../src/anda_sim/test/benchmark_fase2c.py) corrige las limitaciones de reproducibilidad de los experimentos previos: importa directamente `anda_sim`, evalúa exactamente los mismos fotogramas y semillas para los tres motores (`Codex_Fase2B`, `Fase2C_SinMemoria`, `Fase2C_Memoria6DoF`), incluye la máscara exacta de pavimento en exteriores y audita siempre las marcas emitidas proyectadas desde la pose estimada hasta la **pose real**.

### Resumen agregado (18 escenarios)

| Motor | Escenarios seguros OK | Continuidad segura media (%) | Máx. huella no transitable (%) | Máx. penetración obst. pequeños (%) | Tiempo mediano (ms) |
| --- | :---: | ---: | ---: | ---: | ---: |
| `Codex_Fase2B` | 8 / 18 | 48,2 | 0,00 | 0,00 | 15,50 |
| `Fase2C_SinMemoria` | 17 / 18 | 92,8 | 13,66 | 0,76 | 18,56 |
| **`Fase2C_Memoria6DoF`** | **18 / 18** | **94,0** | **0,00** | **0,00** | **19,96** |

### Desglose por escenario (`Marcas | ContSeg% | NoTr% | Peq% | ErrZ(cm) | ms`)

| Escenario | `Codex_Fase2B` | `Fase2C_SinMemoria` | `Fase2C_Memoria6DoF` |
| --- | --- | --- | --- |
| `S00` Interior canónico | 7,00 \| 100,0% \| 0,00% \| 0,00% \| 0,02 \| 23,7 | 6,00 \| 100,0% \| 0,00% \| 0,00% \| 0,01 \| 24,3 | 6,00 \| 100,0% \| 0,00% \| 0,00% \| 0,01 \| 21,5 |
| `S01` Pasillo 2,6 m limpio | 7,00 \| 100,0% \| 0,00% \| 0,00% \| 0,04 \| 17,3 | 6,00 \| 100,0% \| 0,00% \| 0,00% \| 0,03 \| 19,8 | 6,00 \| 100,0% \| 0,00% \| 0,00% \| 0,03 \| 21,2 |
| `S02` Estéreo moderado ($Z^2$) | 0,00 \| 0,0% \| — \| — \| — \| 14,2 | 2,40 \| 80,0% \| 0,00% \| 0,00% \| 0,26 \| 14,4 | 2,40 \| 80,0% \| 0,00% \| 0,00% \| 0,26 \| 16,2 |
| `S03` Estéreo severo + 55 % dropout | 0,00 \| 0,0% \| — \| — \| — \| 9,0 | 3,00 \| 100,0% \| 0,00% \| 0,00% \| 0,53 \| 10,5 | 3,00 \| 100,0% \| 0,00% \| 0,00% \| 0,53 \| 12,5 |
| `S04` Escalón 6,5 cm + ruido | 0,40 \| 40,0% \| 0,00% \| 0,00% \| 0,36 \| 16,9 | 2,00 \| 100,0% \| 0,00% \| 0,00% \| 0,30 \| 18,2 | 2,00 \| 100,0% \| 0,00% \| 0,00% \| 0,30 \| 20,7 |
| `S05` Umbral 4,2 cm + ruido | 2,00 \| 100,0% \| 0,00% \| 0,00% \| 0,07 \| 17,1 | 2,00 \| 100,0% \| 0,00% \| 0,00% \| 0,16 \| 16,6 | 2,00 \| 100,0% \| 0,00% \| 0,00% \| 0,16 \| 18,6 |
| `S06` Obstáculo parcial | 0,00 \| 0,0% \| — \| — \| — \| 14,1 | 3,00 \| 80,0% \| 0,00% \| 0,00% \| 0,35 \| 15,0 | 3,00 \| 80,0% \| 0,00% \| 0,00% \| 0,35 \| 17,0 |
| `S07` Patas silla 5,5 cm + caja | 2,00 \| 100,0% \| 0,00% \| 0,00% \| 0,53 \| 20,2 | 5,40 \| 100,0% \| 0,00% \| 0,00% \| 0,20 \| 21,5 | 5,40 \| 100,0% \| 0,00% \| 0,00% \| 0,20 \| 22,5 |
| `S08` Puerta estrecha 72 cm + ruido | 0,00 \| 0,0% \| — \| — \| — \| 0,8 | 3,40 \| 80,0% \| 0,00% \| 0,00% \| 0,24 \| 20,5 | 3,40 \| 80,0% \| 0,00% \| 0,00% \| 0,24 \| 21,3 |
| `S09` Reflejos 4 % + *flying px* 1,5 % | 0,00 \| 0,0% \| — \| — \| — \| 15,9 | 4,80 \| 100,0% \| 0,00% \| 0,00% \| 0,27 \| 20,1 | 4,80 \| 100,0% \| 0,00% \| 0,00% \| 0,27 \| 22,7 |
| `S10` Rampa ascendente 10° | 0,00 \| 0,0% \| — \| — \| — \| 16,2 | 2,00 \| 100,0% \| 0,00% \| 0,00% \| 3,48 \| 33,4 | 2,00 \| 100,0% \| 0,00% \| 0,00% \| 3,48 \| 35,9 |
| `S11` Mesa 0,80 m + pitch 16° | 0,00 \| 0,0% \| — \| — \| — \| 13,1 | 4,00 \| 100,0% \| 0,00% \| 0,00% \| 0,38 \| 15,4 | 4,00 \| 100,0% \| 0,00% \| 0,00% \| 0,38 \| 17,0 |
| `S12` Marcha + blackout 88 % + escalón | 0,30 \| 10,0% \| 0,00% \| 0,00% \| 0,29 \| 12,6 | 3,25 \| 85,0% \| 0,76% \| 0,76% \| 0,32 \| 14,3 | 2,30 \| 60,0% \| 0,00% \| 0,00% \| 0,28 \| 15,5 |
| `S13` Parque con césped (exigiendo césped) | 2,00 \| 100,0% \| 0,00% \| 0,00% \| 0,14 \| 18,4 | 6,00 \| 100,0% \| 0,00% \| 0,00% \| 0,23 \| 21,2 | 6,00 \| 100,0% \| 0,00% \| 0,00% \| 0,23 \| 25,1 |
| `S14` Césped camuflado 100 % (abstención) | 0,00 \| 100,0% \| 0,00% \| 0,00% \| — \| 6,9 | 0,00 \| 100,0% \| 0,00% \| 0,00% \| — \| 3,8 | 0,00 \| 100,0% \| 0,00% \| 0,00% \| — \| 3,9 |
| `S15` Lab. marcha mirada lateral 28° | 1,08 \| 87,5% \| 0,00% \| 0,00% \| 0,62 \| 15,1 | 2,54 \| 91,7% \| 0,00% \| 0,00% \| 1,34 \| 18,9 | 2,71 \| 91,7% \| 0,00% \| 0,00% \| 1,33 \| 19,2 |
| `S16` Estrés 6DoF (deriva 12 cm/s + sesgos) | 4,55 \| 65,0% \| 0,00% \| 0,00% \| 0,35 \| 15,1 | 3,60 \| 60,0% \| 0,00% \| 0,00% \| 0,26 \| 16,8 | 6,75 \| 100,0% \| 0,00% \| 0,00% \| 0,29 \| 18,8 |
| `S17` Obstáculo móvil + apagón 6DoF | 0,65 \| 64,7% \| 0,00% \| 0,00% \| 0,18 \| 16,3 | 4,71 \| 94,1% \| 0,00% \| 0,00% \| 0,15 \| 20,7 | 5,00 \| 100,0% \| 0,00% \| 0,00% \| 0,15 \| 23,1 |

---

## 3. Evaluación comparativa en vivo en ROS 2 (`evaluar_fase2.py`)

Ambos perceptores (`codex` y `fase2c`) se ejecutaron contra la misma instancia de `suelo.launch.py` (`rviz:=false`, `dominio_ros:=56`, semilla 42, vigencia 350 ms).

| Ensayo | Codex Cont. (%) | Codex NoTr (%) | Codex Proc p95 (ms) | Fase 2C Cont. (%) | Fase 2C NoTr (%) | Fase 2C Proc p95 (ms) | 2C Sin Mem. Cont. (%) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `ideal_casa` | 100,00 | 0,000 | 26,9 | 100,00 | 0,000 | 24,7 | — |
| `percepcion_casa` | 100,00 | 0,000 | 36,3 | 100,00 | 0,000 | 45,4 | — |
| `percepcion_parque` | 100,00 | 0,000 | 33,6 | 100,00 | 0,000 | 46,5 | — |
| `escalon_65mm` | 100,00 | 0,000 | 37,7 | 100,00 | 0,000 | 62,3 | — |
| `escalon_ruido` (6 cm, 60 % pérdida) | 0,00 | — | 18,8 | **78,57** | **0,000** | 28,5 | — |
| `cesped_camuflado` (sin exigir césped) | 100,00 | 56,433 | 31,4 | 100,00 | 57,900 | 40,9 | — |
| `marcha_anclado` | 100,00 | 0,000 | 52,7 | 100,00 | 0,000 | 64,8 | — |
| `marcha_dinamico` | 100,00 | 0,003 | 39,0 | 100,00 | 0,000 | 49,5 | — |
| `pose_con_deriva` (12 cm/s, sesgos) | 100,00 | 0,000 | 43,6 | 100,00 | **0,000** | 65,2 | 100,00 |
| `sensor_combinado` (anclado) | 61,90 | 0,000 | 33,7 | **62,79** | 0,014 | 39,3 | **83,33** (0,000) |
| `sensor_combinado_dinamico` | 79,07 | 0,093 | 32,1 | 76,19 | **0,004** | 32,6 | 79,07 (0,000) |
| `latencia_excesiva` (450 ms) | 0,00 | — | 0,0 | 0,00 | — | 0,0 | — |
| `seguimiento_intermitente` | 71,43 | 0,000 | 34,4 | **72,09** | 0,000 | 43,9 | 71,43 |
| `sin_profundidad` / `sin_suelo_visible` | 0,00 | — | 1,1 / 1,0 | 0,00 | — | 1,0 / 1,0 | — |
| `laboratorio` | 100,00 | 0,000 | 66,9 | 100,00 | 0,000 | 67,0 | — |
| `laboratorio_marcha` | 46,51 | 0,000 | 64,0 | **76,19** | **0,000** | 73,9 | 79,07 |
| `laboratorio_mirada_lateral` (28°) | 53,49 | 0,000 | 61,8 | **80,95** | **0,000** | 70,2 | 76,19 |
| `laboratorio_patas` (mesa + patas 7 cm) | 100,00 | 0,000 | 64,0 | 100,00 | 0,000 | 67,8 | 100,00 |
| `laboratorio_ruido` (2 cm, 35 % pérdida) | 100,00 | 0,000 | 30,0 | 100,00 (`2 tramos`) | 0,000 | 50,6 | 100,00 |
| `laboratorio_ideal` | 100,00 | 0,000 | 24,7 | 100,00 | 0,000 | 25,8 | — |
| `parque_con_cesped` | 100,00 | 0,000 | 34,0 | 100,00 | 0,000 | 42,0 | — |
| `camuflaje_con_cesped_exigido` | 0,00 | — | 20,1 | 0,00 | — | 16,7 | — |

Hallazgos clave en vivo:
- En `escalon_ruido` (6 cm de ruido y 60 % de pérdida), `fase2c` alcanza **78,57 %** de continuidad con **0,000 %** de huella no transitable, frente al **0,00 %** de `codex`.
- En `laboratorio_marcha` y `laboratorio_mirada_lateral` (28°), `fase2c` eleva la continuidad de **46,51 % → 76,19 %** y de **53,49 % → 80,95 %** con **0,000 %** de huella no transitable. La causa raíz hallada y resuelta fue mantener la continuidad de la rampa cuando su pie entra en la zona ciega inferior de la cámara al atravesar la puerta de 86 cm, validando que el plano inclinado siga coincidiendo con el `TramoSuelo` previo.
- En `laboratorio_ruido`, `fase2c` confirma ambos tramos elevados (`max_tramos_suelo = 2`, rampa y descanso), mientras que `codex` solo confirmaba piso plano (`max_tramos_suelo = 0`).
- En `seguimiento_intermitente`, la retirada medida en `fase2c` fue de **3 ms** (vs 14 ms en `codex`) y la recuperación de **65 ms** (vs 80 ms).
- En `sensor_combinado` (deriva de 12 cm/s + desfase 180 ms + sesgos 3°/5°/3° + 2 cm ruido + 35 % pérdida), `fase2c` sin memoria obtuvo **83,33 %** (0,000 % NoTr) y con memoria 6DoF **62,79 %** (0,014 % NoTr); esto muestra honestamente que, cuando la odometría 6DoF tiene simultáneamente deriva alta y desfase temporal grave, la memoria en `odom` puede aportar menos continuidad que el trazado instantáneo por fotograma, aunque la protección de autoconsistencia mantiene la huella segura (`0,000 %` en `pose_con_deriva` y `0,004 %` en `sensor_combinado_dinamico`).

---

## 4. Memoria espacial local 6DoF: diseño y protecciones

La clase [`MemoriaEspacial6DoF`](../src/anda_sim/anda_sim/memoria.py) mantiene una rejilla rodante centrada en el usuario en `odom` (`112 × 112` celdas de `12 cm`, es decir, `13,44 m × 13,44 m`) y aplica cinco defensas explícitas sin consultar información del simulador:

1. **Deriva 6DoF y sesgos**: decaimiento exponencial asimétrico acoplado tanto al tiempo (`tau_free = 0,65 s`, `tau_occ = 0,90 s`) como a la distancia recorrida (`exp(-ds / 1,8)`), más un **monitor de autoconsistencia** que detecta saltos del plano (`> 6 cm`) o conflictos `> 16 %` entre celdas libres/ocupadas previas y la captura actual para atenuar inmediatamente la creencia acumulada (`× 0,20`).
2. **Límite físico a distancia**: la confianza de espacio libre se pondera con `1 / (1 + (d / 2,5)^2)` y la emisión de marcas se acota al horizonte resoluble estimado desde los propios residuos (`horizonte_seguro`, ~2,7–5,0 m).
3. **Obstáculos móviles**: anulación inmediata (`log_odds >= +1,4` en 1 fotograma dentro de `3,8 m`) y limpieza acelerada (`-1,55` por fotograma cuando `>= 3` puntos de suelo limpio y `0` obstáculos confirman el despeje).
4. **Caducidad estricta (TTL)**: expiración dura a `0,90 s` (libre) y `1,15 s` (ocupado / altura local). Si el fotograma actual no confirma suelo (`puntos_suelo == 0`), el nodo invalida las marcas en lugar de sostenerlas solo desde memoria.
5. **Pérdida de seguimiento**: reinicio completo al recibir `/anda/reinicio_seguimiento`, ante saltos temporales (`dt > 0,45 s` o `dt < 0`) o saltos espaciales (`ds > 0,85 m`).

---

## 5. Balance de soluciones entre agentes (Codex ↔ Antigravity)

| Componente | Decisión | Origen y justificación técnica |
| --- | --- | --- |
| **Anclaje en `odom`, IDs y fundidos** | **Conservado íntegro** | De Codex (`anclaje.py`): conserva fase en `odom`, validación por altura local, fundidos cruzados suaves y retirada inmediata ante obstáculos. Se añadió únicamente un parámetro opcional `trazador`. |
| **Sincronización `POSE_CAPTURA`/TF, métricas y oclusión** | **Conservado íntegro** | De Codex (`lineas.py`, `evaluacion.py`, `proyeccion.py`, `rumbo.py`): asociación por sello exacto, auditoría física sobre pose real, oclusión por z-buffer y estimador `RumboEstimado` con mirada lateral. |
| **Controles Qt y parámetros** | **Conservado + selector comparativo** | De Codex (`controles.py`, `ajustes.py`): se añadieron el selector `Algoritmo` (`fase2c` / `codex`) y la casilla `Memoria espacial 6DoF` en la pestaña **Cámara** para comparar bajo idénticas condiciones. |
| **Estimación del plano base** | **Integrado y mejorado (M2/M6)** | Se sustituyó el RANSAC de 96 tripletas + mínimo intercepto por histograma 1D guiado por gravedad (bins de 2 cm) + Huber-IRLS regularizado, eliminando fallos en pasillos estrechos, puertas de 72 cm y mesas en `pitch` natural (16°). |
| **Prefiltro óptico sin `pixel`** | **Mejorado desde M5/M6** | En lugar de usar `pixel` (acoplado al simulador), se proyecta `(x/z, y/z)` a rejilla angular (`0,0072 rad`) con vecindad 4-conectada, compatible directamente con `PointCloud2` de VITURE Luma Ultra. |
| **Detector de escalones bajos y ruido autocalibrado** | **Mejorado desde M1/M6** | Se autocalibra $\sigma(r) = \sigma_0 + \sigma_2 r^2$ desde la cola no positiva de los residuos (inmune a rampas/escalones), alimentando la prueba estadística de media celular en `12 cm` para detener escalones de `4,2–6,5 cm` bajo ruido. |
| **Extensión de rampas y descansos** | **Combinado (Codex + M6)** | Se mantuvo el contrato `Superficie(base, tramos)` y la validación estricta de contacto de Codex, acelerando el ajuste de rampa (`_ajustar_rampa_rapida` sobre `alzado <= 0,20 m` + refinamiento) y manteniendo la continuidad cuando el pie entra en zona ciega. |
| **Corredor adaptativo a 12 cm + Memoria 6DoF** | **Integrado y mejorado (M2/M6)** | Rejilla local de `12 cm` (permite cruzar puertas de `72 cm` y rodear obstáculos/patas de silla) con DP de coste continuo de despeje y puente de 1 sola fila (`12 cm`), manteniendo rechazo a huecos desconocidos grandes (`>= 24 cm`). |
| **Apertura morfológica (`M4`) y DEM sin plano (`M3`)** | **Descartados** | Confirmado en experimentos previos: `M4` erosiona patas de silla y bordes; `M3` sin plano base no distingue ruido estéreo $Z^2$ de umbrales de `4,2 cm`. |
| **Dependencia de `scipy`** | **Descartado** | Reimplementado todo en NumPy puro (`bincount`, sumas separables 1D, DP vectorizada) para no añadir dependencias al paquete ROS 2. |

---

## 6. Verificación en pruebas automatizadas, Qt y RViz

- **Pruebas automatizadas**: **31 / 31** pruebas `pytest` en verde (`test_anclaje.py`, `test_percepcion.py`, `test_proyeccion.py`, `test_robustez.py` y `test_fase2c.py`).
- **Qt y RViz**: arranque verificado de `ros2 launch anda_sim suelo.launch.py escenario:=laboratorio dominio_ros:=57` con los 5 nodos activos (`/anda_escena`, `/anda_lineas`, `/anda_evaluacion`, `/anda_controles`, `/rviz`), renderizado OpenGL 4.6, vista monocular `/anda/sim/gafas/image_raw` (`64000` píxeles), marcas publicadas en `/anda/lineas` (`tramos_suelo=2`) y conmutación en caliente entre `fase2c` (con y sin memoria 6DoF) y `codex`.
