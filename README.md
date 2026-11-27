# ANDA · Simulador de marcas de paso

ANDA simula unas gafas en ROS 2 Jazzy y dibuja marcas sobre el piso transitable. Puedes recorrer una casa, un parque o un laboratorio y avanzar sobre marcas fijas en el suelo. Un giro sostenido permite orientar las próximas marcas hacia otro corredor.

La **fase 2C** (rama `antigravity/anda-fase-2c`) integra percepción geométrica guiada por gravedad, filtro óptico sin índice de píxel, detección estadística de escalones bajos y memoria espacial local 6DoF dentro de la arquitectura de fase 2B (`codex/anda-fase-2`), incorporando en Qt un selector para comparar ambos perceptores en las mismas condiciones. Las etiquetas `anda-fase-1` (`e9f42e1`) y `anda-fase-2` (`e4aebb8`) permiten consultar las versiones de referencia. Puedes abrir la fase 2 anterior junto a la actual con `git worktree add --detach ../anda-fase-2-base anda-fase-2` y compilarla desde ese directorio.

## Inicio rápido

Necesitas un entorno Linux con **ROS 2 Jazzy**, `rosdep` inicializado, `colcon` y acceso a una sesión gráfica para RViz. Si ya tienes el contenedor `ros-jazzy` en Fedora, ejecuta estos pasos dentro de él. [Guía oficial del espacio de trabajo de ROS 2](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Tutorials/Beginner-Client-Libraries/Creating-A-Workspace/Creating-A-Workspace.rst)

```bash
git clone https://github.com/Miguellunab/Simulacion-ANDA.git
cd Simulacion-ANDA
git switch antigravity/anda-fase-2c
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src/anda_sim --ignore-src --rosdistro jazzy -y
colcon build --symlink-install --packages-select anda_sim
source install/setup.bash
ros2 launch anda_sim suelo.launch.py
```

El comando abre la casa con la cámara de percepción. Puedes elegir `escenario:=exterior` para el parque, `escenario:=estres` para una casa con un escalón de 6,5 cm y una plataforma del mismo color que el piso, `escenario:=laboratorio` para una puerta de 86 cm, una rampa con descanso, una mesa del color del piso y un obstáculo de 7,2 cm, o `camara:=ideal` para usar el sensor de referencia. El panel **ANDA · Movimiento** permite cambiar de cámara y escenario durante la ejecución.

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

En **Cámara**, elige **Algoritmo** (`Fase 2C · Híbrido + memoria 6DoF` o `Codex · Fase 2B`), activa o desactiva **Memoria espacial 6DoF**, y ajusta la tolerancia base, la pendiente máxima y la altura de cámara esperada. El filtro verde bloquea el césped por color. **Exigir evidencia de césped para confirmar el sendero** hace que el detector se abstenga cuando carece de ese contraste observable. En **Sensores**, puedes degradar profundidad, cadencia, latencia y seguimiento. El camuflaje del césped permite probar el caso en que ambas superficies se parecen. En **Métricas**, observa el algoritmo activo, precisión, recuperación, latencia, errores de pose y huella no transitable.

**Vista de las gafas** muestra el fondo desde la pose real simulada y proyecta las marcas desde la estimación disponible. La oclusión por profundidad está activa inicialmente. Desactívala para inspeccionar marcas que el renderizador oculta detrás de objetos. La auditoría de la huella mide las marcas emitidas en ambos casos. **Cámara RGB sintética** muestra la imagen capturada. [Especificaciones de VITURE](https://www.viture.com/en-US/academy/xr-glasses/luma-series)

Para iniciar en modo dinámico o elegir perceptor desde el arranque, ejecuta `ros2 launch anda_sim suelo.launch.py modo:=dinamico` o `ros2 launch anda_sim suelo.launch.py perceptor:=codex`.
Puedes ejecutar con `rviz:=false` para recopilar métricas en consola, o añadir `qt:=true` para abrir solo el panel.

## Estructura

| Ubicación | Contenido |
| --- | --- |
| [`src/anda_sim/`](src/anda_sim/) | Paquete ROS 2, guía técnica y diagnóstico. |
| [`src/anda_sim/anda_sim/`](src/anda_sim/anda_sim/) | Escena sintética, sensor, movimiento y generación de marcas. |
| [`src/anda_sim/launch/`](src/anda_sim/launch/) | Arranque de los nodos y de RViz. |
| [`src/anda_sim/config/`](src/anda_sim/config/) | Configuración de RViz. |
| [`docs/integracion-gafas.md`](docs/integracion-gafas.md) | Propuesta para conectar sensores de unas gafas reales. |
| [`docs/evaluacion-fase-2c.md`](docs/evaluacion-fase-2c.md) | Comparativa Codex vs. Fase 2C, memoria 6DoF y benchmark reproducible. |
| [`docs/evaluacion-fase-2b.md`](docs/evaluacion-fase-2b.md) | Comparación, casos geométricos y límites de la fase 2B. |
| [`docs/evaluacion-fase-2.md`](docs/evaluacion-fase-2.md) | Referencia de los ensayos originales de la fase 2. |
| [`AGENTS.md`](AGENTS.md) | Instrucciones para trabajar en el repositorio. |
