# ANDA · Simulador de marcas de paso

ANDA simula unas gafas en ROS 2 Jazzy y dibuja marcas sobre el piso transitable. Puedes recorrer una casa, un parque o un laboratorio y avanzar sobre marcas fijas en el suelo. Un giro sostenido permite orientar las próximas marcas hacia otro corredor.

La **fase 2D** (rama `antigravity/anda-fase-2d`, basada en `antigravity/anda-fase-2c`) incorpora el **Modo de asistencia básica V1** (`basico_v1`), activo por defecto y seleccionable desde el panel Qt, diseñado para espacios interiores amplios con suelo plano: prioriza la estabilidad visual, marcas ancladas invariantes sin parpadeo, respuesta rápida al cambio de dirección y menor carga computacional, manteniendo intactos los modos avanzados anteriores (**Fase 2C** y **Codex Fase 2B**) para comparación e investigación.

## Inicio rápido

Desde la raíz del worktree `anda-fase-2d` (directamente desde tu terminal de Fedora, sin entrar manualmente a Distrobox):

```bash
./anda compilar
./anda ejecutar
```

Comandos equivalentes directos con `ros2` (el entorno detecta automáticamente el worktree activo según tu directorio actual):

```bash
ros2 launch anda_sim suelo.launch.py
ros2 launch anda_sim suelo.launch.py perceptor:=fase2c
ros2 launch anda_sim suelo.launch.py perceptor:=codex
```

Atajos del script `./anda`:
- `./anda ejecutar` — Inicia ANDA con **Básico V1** (por defecto), Qt y RViz.
- `./anda avanzado` — Inicia ANDA con **Avanzado Fase 2C**.
- `./anda codex` — Inicia ANDA con **Codex Fase 2B**.
- `./anda compilar` — Compila `anda_sim` dentro de este worktree.
- `./anda probar` — Ejecuta todas las pruebas automatizadas (`pytest`).
- `./anda comparar` — Ejecuta la comparativa de estabilidad visual y rendimiento (`basico_v1` vs `fase2c` vs `codex`).
- `./anda ruta` — Comprueba qué compilación de `anda_sim` está cargando `ros2`.

El comando abre la casa con la cámara de percepción. Puedes elegir `escenario:=exterior` para el parque, `escenario:=estres` para una casa con un escalón de 6,5 cm y una plataforma del mismo color que el piso, `escenario:=laboratorio` para una puerta de 86 cm, una rampa con descanso, una mesa del color del piso y un obstáculo de 7,2 cm, o `camara:=ideal` para usar el sensor de referencia. El panel **ANDA · Movimiento** permite cambiar de modo de asistencia, cámara y escenario durante la ejecución.

## Controles

| Control | Acción |
| --- | --- |
| **W / S** | Avanzar o retroceder según la dirección de la mirada. |
| **A / D** | Desplazarte a izquierda o derecha. |
| **Girar la mirada** | Mirar hacia los lados o hacia atrás. |
| **Marcha independiente de la mirada** | Activa **Rumbo de marcha** para dirigir WASD sin cambiar la orientación de la cámara. |
| **Mirar hacia abajo** y **Altura de las gafas** | Ajustar el punto de vista de la cámara. |
| **Volver al inicio** | Recuperar la pose inicial del escenario. |

Mantén el foco en **ANDA · Movimiento** para usar el teclado. Puedes caminar en diagonal y pisar el césped. Las paredes y los objetos frenan el movimiento.

En **Anclaje**, alterna entre **Anclaje adaptativo** y **Dinámico por captura**. El anclaje conserva los extremos confirmados al caminar y revalida la huella con cada captura. Si un paso se estrecha, ajusta el ancho o retira las marcas bloqueadas. **Fuente del rumbo** permite comparar la estimación por desplazamiento y geometría con la dirección óptica. **Automático** usa la estimación en Anclado y la mirada en Dinámico. Un giro sostenido por encima de 20° puede iniciar el fundido entre corredores.

En **Líneas**, elige color, grosor, longitud máxima, separación, cantidad del corredor y vigencia desde la captura. Durante un fundido pueden verse las marcas entrantes y salientes a la vez. En **Cabeza**, ajusta la oscilación y el temblor. En **Vista**, ajusta los campos visuales, la opacidad, el borde cian y la oclusión.

En la parte superior de **ANDA · Movimiento**, el selector **Modo de asistencia** permite alternar en caliente entre **Básico V1 · Estable (interiores)** (activo por defecto), **Avanzado · Fase 2C (híbrido + 6DoF)** e **Investigación · Codex Fase 2B**. En **Cámara**, puedes activar o desactivar **Memoria espacial 6DoF** (disponible en `basico_v1` y `fase2c`), y ajustar la tolerancia base, la pendiente máxima y la altura de cámara esperada. El filtro verde bloquea el césped por color. **Exigir evidencia de césped para confirmar el sendero** hace que el detector se abstenga cuando carece de ese contraste observable. En **Sensores**, puedes degradar profundidad, cadencia, latencia y seguimiento. El camuflaje del césped permite probar el caso en que ambas superficies se parecen. En **Métricas**, observa el modo activo, precisión, recuperación, tiempo de proceso, latencia, errores de pose y huella no transitable.

**Vista de las gafas** muestra el fondo desde la pose real simulada y proyecta las marcas desde la estimación disponible. La oclusión por profundidad está activa inicialmente. Desactívala para inspeccionar marcas que el renderizador oculta detrás de objetos. La auditoría de la huella mide las marcas emitidas en ambos casos. **Cámara RGB sintética** muestra la imagen capturada. [Especificaciones de VITURE](https://www.viture.com/en-US/academy/xr-glasses/luma-series)

Para iniciar con otro perceptor o modo desde el arranque, ejecuta `./anda avanzado`, `./anda codex` o `ros2 launch anda_sim suelo.launch.py modo:=dinamico`.
Puedes ejecutar con `rviz:=false` para recopilar métricas en consola, o añadir `qt:=true` para abrir solo el panel.

## Estructura

| Ubicación | Contenido |
| --- | --- |
| [`anda`](anda) | Script auxiliar de compilación, ejecución y comparativa desde Fedora o `ros-jazzy`. |
| [`src/anda_sim/`](src/anda_sim/) | Paquete ROS 2, guía técnica y diagnóstico. |
| [`src/anda_sim/anda_sim/`](src/anda_sim/anda_sim/) | Escena sintética, sensor, movimiento, Básico V1 y motores previos. |
| [`src/anda_sim/launch/`](src/anda_sim/launch/) | Arranque de los nodos y de RViz. |
| [`src/anda_sim/config/`](src/anda_sim/config/) | Configuración de RViz. |
| [`docs/integracion-gafas.md`](docs/integracion-gafas.md) | Propuesta para conectar sensores de unas gafas reales. |
| [`docs/evaluacion-fase-2d.md`](docs/evaluacion-fase-2d.md) | Informe de Fase 2D: Modo Básico V1, optimización de rendimiento y estabilidad visual. |
| [`docs/evaluacion-fase-2c.md`](docs/evaluacion-fase-2c.md) | Comparativa Codex vs. Fase 2C, memoria 6DoF y benchmark reproducible. |
| [`docs/evaluacion-fase-2.md`](docs/evaluacion-fase-2.md) | Referencia de los ensayos originales de la fase 2. |
| [`AGENTS.md`](AGENTS.md) | Instrucciones para trabajar en el repositorio. |

## VITURE Luma Ultra en Fedora KDE

Los componentes VITURE se ejecutan desde `tools/viture/`. Para diagnosticar la
cámara frontal y enumerar las pantallas:

```bash
python3 tools/viture/camera.py probe
python3 tools/viture/render.py --list
```

Con la UVC conectada por un enlace de datos USB, abre el vídeo en el portátil con
`python3 tools/viture/camera.py preview --process-width 640`. Para ver las líneas
en las gafas, usa escritorio extendido y ejecuta
`python3 tools/viture/render.py --output HDMI-A-1 --pattern lines`. **Espacio**
oculta la imagen y **Esc** cierra. Confirma el conector en `--list`.

Consulta la [guía de hardware y calibración](docs/viture-camera-renderer.md) para
los modos verificados, los comandos SBS y el contrato con ROS 2.
