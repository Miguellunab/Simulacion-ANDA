# Evaluación de ANDA · Fase 2D (`antigravity/anda-fase-2d`)

La **fase 2D** parte del commit `b1d6a84` de `antigravity/anda-fase-2c` en una rama y worktree independientes, conservando intactos los algoritmos previos (`fase2c` y `codex`) e incorporando el **Modo de asistencia básica V1 (`basico_v1`)**, activo por defecto y seleccionable en caliente desde Qt.

El objetivo de V1 es disponer antes del 18 de diciembre de una primera versión funcional, fluida y visualmente estable para interiores amplios con suelo plano (como preparación directa para las gafas VITURE Luma Ultra).

---

## 1. Qué se simplificó en Básico V1 (`basico_v1.py`)

1. **Percepción enfocada en suelo plano (`segmentar_v1`)**:
   - Se eliminó la búsqueda y reconstrucción de rampas y descansos elevados (`extender_relieve`), así como el filtro angular 4-conectado pixel a pixel y el ajuste completo de plano desde histograma en cada fotograma cuando ya existe un plano válido reciente (`<= 0,5 s`).
   - Se utiliza bloqueo temporal del plano con validación rápida de inliers y refinamiento Huber-IRLS de 2 iteraciones solo cada 5 fotogramas o cuando la mediana de residuo supera 1,5 cm.
   - Se mantiene la comprobación de obstáculos en rejilla XY de 16 cm (objetos sólidos, patas de silla, fosos sin suelo y escalones bajos coherentes desde ~4 cm).
2. **Corredor frontal sencillo en lugar de programación dinámica**:
   - Se reemplazó el buscador DP multi-camino (`_elegir_trayecto_2c`) por un corredor recto frontal alineado con la trayectoria anclada (`_corredor_frontal_spans`), que recorta laterales ante obstáculos y se detiene delante de obstáculos bloqueantes sin intentar rodearlos automáticamente.
3. **Invarianza geométrica de marcas ancladas**:
   - Se eliminó el encogimiento progresivo por distancia (`min(longitud/2, 0.74 + 0.40 * d)`) y la regla `renovar()` que destruía y recreaba marcas existentes al entrar en el FOV cercano.
   - Una vez creada y anclada en `odom`, cada marca conserva su `id`, extremos, orientación y longitud hasta que el usuario la rebasa por detrás, un obstáculo confirmado la invade (con histéresis de 6 cm: nacimiento `margen + 8 cm`, retención `margen + 2 cm`) o cambia la cota del suelo (`> 6 cm`).
4. **Estimación de rumbo sin trabarse (`RumboV1`)**:
   - Se eliminó la realimentación del corredor viejo (`corredor` al 55 %) que mantenía orientaciones caducas.
   - La estimación por desplazamiento solo actúa con movimiento activo reciente (`vel_rec >= 0,25 m/s` y ventana corta de `0,42 s`) alineado frontalmente dentro de `±40°` con la mirada. Caminar en diagonal (`45°`), dar paso lateral (`90°`), retroceder (`180°`) o detenerse devuelve inmediatamente el control a la mirada frontal.
5. **Histéresis de giro ágil (`AnclajeBasicoV1`)**:
   - Zona muerta (`10°` por defecto) y umbral de disparo (`max(14°, zona_muerta + 4°)`), pero confirmación rápida para giros intencionales (`0,55 × espera_giro_ms` entre 14° y 35°; `0,30 × espera_giro_ms` por encima de 35°; `0 ms` si el corredor estaba vacío) y fundidos breves (`<= 140 ms` entrada, `<= 160 ms` salida).
6. **Memoria espacial ligera (`MemoriaLigeraV1`)**:
   - Rejilla rodante compacta de `64 × 64` celdas de `16 cm` (`10,24 m × 10,24 m`, 3× menos celdas que Fase 2C), con TTL estricto (`0,85 s` libre / `0,65 s` ocupado), despeje acelerado cuando se retira un obstáculo y monitor de autoconsistencia ante deriva 6DoF.

---

## 2. Qué se optimizó en todo el simulador

| Componente | Causa raíz medida | Optimización aplicada |
| --- | --- | --- |
| `lineas.py` | `np.einsum('ij,jk->ik', ...)` sobre nube `float32` × matriz `float64` consumía ~7,0–7,8 ms por frame | Sustituido por producto matricial BLAS `puntos_cam.astype(np.float64) @ rotacion + origen` (~2,1 ms) |
| `lineas.py` | Deserialización con `read_points` y consultas de 22 parámetros a 50 Hz | Lectura zero-copy `np.frombuffer` para `CLOUD_DTYPE`/`IDEAL_DTYPE` + caché `_params_sucios` |
| `lineas.py` / `escena.py` | Serialización de `prediccion`, `imagen`, `info` y `etiquetas` aunque nadie esté suscrito | Publicación condicionada a `get_subscription_count() > 0` |
| `basico_v1.py` | Recálculo de rejilla completa cuando ya están pobladas las 8 filas + `plano.altura` sobre 36k puntos | Saltar `_rejilla_frontal` si el corredor frontal ya tiene las `cantidad` filas válidas; filtrar `otros` antes de calcular `z_rel`; índices `int32` |
| `escena.py` | Lectura repetida de parámetros en 4 timers (`100 Hz` + `30 Hz` + `20 Hz` + `10 Hz`) y `np.where` innecesario en `impactos()` | Caché `_params_sucios` en `sincronizar_escena()` y rama rápida sin `np.where` cuando no hay rayos paralelos |
| `proyeccion.py` | Cálculos por rayo sobre los ~20.000 píxeles de la abertura para cada marca aunque quede fuera | Pre-filtrado por signo y rango de denominador (`distancia > 0,05` y `<= limite`) antes de calcular coordenadas locales |

---

## 3. Resultados medidos: estabilidad visual, respuesta y rendimiento

### 3.1 Evaluación prolongada de estabilidad visual (`evaluar_estabilidad_2d.py`)

7 secuencias de 6 a 8 s a 10 Hz (`R1`–`R7`), comparando `basico_v1`, `fase2c` y `codex`:

| Escenario prolongado | `basico_v1` Cont% / Parp/s / Mut/s / Med(ms) | `fase2c` Cont% / Parp/s / Mut/s / Med(ms) | `codex` Cont% / Parp/s / Mut/s / Med(ms) |
| --- | :---: | :---: | :---: |
| `R1` Reposo prolongado (ruido + pérdida) | **100,0%** / **0,00** / **0,00** / **10,52** | 98,3% / 1,67 / 18,17 / 24,61 | 100,0% / 0,00 / 11,00 / 17,88 |
| `R2` Recorrido recto abierto | **100,0%** / **0,00** / **0,00** / **3,51** | 100,0% / 0,00 / 11,14 / 20,42 | 100,0% / 0,00 / 11,57 / 13,73 |
| `R3` Giros (mirada breve 28° + giro 45°) | **100,0%** / **0,00** / **0,00** / **7,33** (`giro=400ms`) | 100,0% / 0,00 / 0,00 / 20,55 (`giro=800ms`) | 100,0% / 0,00 / 0,00 / 13,14 (`giro=800ms`) |
| `R4` Diagonal + mirada lateral + retorno | **100,0%** / `diag=0,0°` / `ret0.5s=0,0°` / **7,04** | 100,0% / `diag=32,6°` / `ret0.5s=0,0°` / 20,63 | 90,0% / `diag=32,6°` / `ret0.5s=0,0°` / 12,58 |
| `R5` Paso lateral y retroceso | **100,0%** / **0,00** / **0,00** / **7,37** | 100,0% / 0,00 / 0,00 / 25,18 | 100,0% / 0,00 / 0,00 / 16,94 |
| `R6` Aproximación a obstáculos (`interior`) | **94,3%** / **0,14** / **0,00** / **10,09** | 80,0% / 1,14 / 9,86 / 22,69 | 74,3% / 0,29 / 13,00 / 16,33 |
| `R7` Apagón y recuperación | **100,0%** / **0,00** / **0,00** / **3,07** | 100,0% / 0,00 / 2,20 / 20,57 | 100,0% / 0,00 / 2,20 / 14,01 |

En todos los escenarios anteriores `basico_v1` mantuvo **0,000 %** de huella no transitable y **0,00 cm** de variación en longitud de marcas ya ancladas.

### 3.2 Pruebas en vivo sobre ROS 2 (`evaluar_fase2.py` y prueba prolongada Qt + RViz)

- En vivo sobre `suelo.launch.py` tras la optimización BLAS de `lineas.py`:
  - `percepcion_casa`: `basico_v1` obtuvo **100 %** de continuidad, **0,000 %** huella no transitable, precisión **99,91 %** y `proceso_p95_ms = 23,00 ms` (frente a `43,08 ms` en `fase2c` y `34,96 ms` en `codex`).
  - `marcha_anclado`: **100 %** de continuidad, `proceso_p95_ms = 25,39 ms` (frente a `55,71 ms` en `fase2c` y `47,91 ms` en `codex`), `huella_no_transitable = 0,0035 %` (4 muestras de borde sobre 114.052).
  - `escalon_65mm`: **100 %** de continuidad delante del escalón, **0,000 %** huella no transitable y `proceso_p95_ms = 20,26 ms` (frente a `56,57 ms` en `fase2c`).
  - `seguimiento_intermitente`: retirada en **5 ms** y recuperación en **49 ms** (frente a `15 ms` / `69 ms` en `fase2c`).
- En la prueba prolongada en vivo con **Qt y RViz abiertos simultáneamente** (`21 s`: reposo, marcha recta, diagonal, lateral, giro 45°, retorno al frente, aproximación a obstáculo y cambio en caliente `basico_v1 ↔ fase2c ↔ basico_v1`):
  - **0 mutaciones** de marcas ancladas, **0 desapariciones** no provocadas por cambio de modo y **0,000 %** de huella no transitable máxima.

---

## 4. Funcionalidades conservadas y limitaciones conocidas de V1

- **Se conserva íntegramente**:
  - Los algoritmos **Avanzado · Fase 2C** (`percepcion_2c.py`, `memoria.py`) e **Investigación · Codex Fase 2B** (`percepcion.py`, `corredor.py`), seleccionables desde Qt o por parámetro `perceptor:=...`.
  - Toda la simulación 6DoF de `escena.py`, oclusión por profundidad en la vista de las gafas, cámara ideal, filtro verde, exigencia de césped en exterior, modo dinámico, métricas JSON en vivo y suite de 31 pruebas previas (más 7 nuevas pruebas de V1 = **38/38 pruebas aprobadas**).
- **Limitaciones conocidas de Básico V1 (intencionadas en esta versión)**:
  - **No reconstruye rampas ni plataformas elevadas** (`laboratorio` se detiene de forma segura antes de la rampa, con `0,000 %` de huella no transitable).
  - **No rodea automáticamente obstáculos centrados**: recorta los laterales cuando hay paso frontal suficiente (`>= 48 cm`), o detiene el corredor ante obstáculos que bloquean el eje frontal.
  - **Asume interiores amplios con suelo aproximadamente plano** (`±12°` por parámetro) y seguimiento 6DoF válido; con deriva extrema prolongada (`12 cm/s`) o ruido estéreo severo (`> 6 cm`), sigue siendo preferible investigar con `fase2c`.

---

## 5. Comandos exactos para compilar, ejecutar y comparar

Desde `/home/miguel/Documentos/anda-fase-2d` en la terminal de Fedora (o dentro de `ros-jazzy`):

```bash
# 1) Compilar la rama antigravity/anda-fase-2d
./anda compilar

# 2) Ejecutar el Modo Básico V1 (activo por defecto, con Qt y RViz)
./anda ejecutar
# o directamente:
ros2 launch anda_sim suelo.launch.py

# 3) Ejecutar el modo Avanzado Fase 2C para comparar visualmente
./anda avanzado
# o directamente:
ros2 launch anda_sim suelo.launch.py perceptor:=fase2c

# 4) Ejecutar pruebas unitarias y comparativa de estabilidad/rendimiento
./anda probar
./anda comparar
```
