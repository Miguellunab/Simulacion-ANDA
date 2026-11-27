# ANDA · Simulador de marcas de paso

ANDA simula unas gafas en ROS 2 Jazzy y dibuja marcas sobre el piso transitable. Puedes recorrer una casa o un parque y avanzar sobre marcas fijas en el suelo. Un giro sostenido permite orientar las próximas marcas hacia otro corredor.

La **fase 2** incorpora percepción de suelo por XYZ y RGB, fallos reproducibles de sensores y métricas de registro espacial. La etiqueta Git `anda-fase-1` identifica la versión funcional anterior (`e9f42e1`). Puedes abrirla junto a la fase 2 con `git worktree add --detach ../anda-fase-1 anda-fase-1` y compilarla desde ese directorio.

## Inicio rápido

Necesitas un entorno Linux con **ROS 2 Jazzy**, `rosdep` inicializado, `colcon` y acceso a una sesión gráfica para RViz. Si ya tienes el contenedor `ros-jazzy` en Fedora, ejecuta estos pasos dentro de él. [Guía oficial del espacio de trabajo de ROS 2](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Tutorials/Beginner-Client-Libraries/Creating-A-Workspace/Creating-A-Workspace.rst)

```bash
git clone https://github.com/Miguellunab/Simulacion-ANDA.git
cd Simulacion-ANDA
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src/anda_sim --ignore-src --rosdistro jazzy -y
colcon build --symlink-install --packages-select anda_sim
source install/setup.bash
ros2 launch anda_sim suelo.launch.py
```

El comando abre la casa con la cámara de percepción. Puedes elegir `escenario:=exterior` para el parque, `escenario:=estres` para una casa con un escalón de 6,5 cm y una plataforma del mismo color que el piso, o `camara:=ideal` para usar el sensor de referencia. El panel **ANDA · Movimiento** permite cambiar de cámara y escenario durante la ejecución.

## Controles

| Control | Acción |
| --- | --- |
| **W / S** | Avanzar o retroceder según la dirección de la mirada. |
| **A / D** | Desplazarte a izquierda o derecha. |
| **Girar la mirada** | Mirar hacia los lados o hacia atrás. |
| **Mirar hacia abajo** y **Altura de las gafas** | Ajustar el punto de vista de la cámara. |
| **Volver al inicio** | Recuperar la pose inicial del escenario. |

Mantén el foco en **ANDA · Movimiento** para usar el teclado. Puedes caminar en diagonal y pisar el césped. Las paredes y los objetos frenan el movimiento.

En **Anclaje**, alterna entre **Anclaje adaptativo** y **Dinámico original**. El primero retira las marcas al rebasarlas y añade otras adelante. Si retrocedes, repone las marcas más cercanas sobre el suelo que la cámara vuelve a confirmar. Si te desplazas lateralmente, puede cambiar a un corredor paralelo sin que tengas que girar la cabeza. Con los ajustes iniciales, los giros de hasta 10° quedan en la zona muerta. Un giro superior a 20° durante unos 400 ms permite evaluar otro camino. Si se confirma un corredor, las marcas cambian de opacidad de forma escalonada en sus posiciones originales.

En **Líneas**, elige color, grosor, longitud máxima, separación, cantidad máxima y vigencia desde la captura. La longitud se recorta si el corredor observado es estrecho. En **Cabeza**, ajusta la oscilación y el temblor. En **Vista**, ajusta los campos visuales, la opacidad y el borde cian.

En **Cámara**, ajusta la tolerancia al plano, la pendiente máxima y el filtro por predominio de verde. En **Sensores**, puedes degradar profundidad, cadencia, latencia y seguimiento. Usa **Camuflaje del césped** para probar el parque cuando suelo y césped se parecen. En **Métricas**, observa la precisión, la recuperación de suelo, la latencia, los errores de pose y la fracción de la huella de las marcas sobre terreno no transitable.

**Vista de las gafas** muestra el fondo desde la pose real simulada y proyecta las marcas desde la estimación disponible. Las marcas pueden verse sobre una superficie incorrecta. La abertura central usa el FOV diagonal configurable y la vista 3D de RViz permite inspeccionar el corredor en `odom`. El panel **Cámara RGB sintética** muestra la imagen capturada. [Especificaciones de VITURE](https://www.viture.com/en-US/academy/xr-glasses/luma-series)

Para iniciar directamente en el modo original, ejecuta `ros2 launch anda_sim suelo.launch.py modo:=dinamico`.
Puedes ejecutar con `rviz:=false` para recopilar métricas en consola, o añadir `qt:=true` para abrir solo el panel.

## Estructura

| Ubicación | Contenido |
| --- | --- |
| [`src/anda_sim/`](src/anda_sim/) | Paquete ROS 2, guía técnica y diagnóstico. |
| [`src/anda_sim/anda_sim/`](src/anda_sim/anda_sim/) | Escena sintética, sensor, movimiento y generación de marcas. |
| [`src/anda_sim/launch/`](src/anda_sim/launch/) | Arranque de los nodos y de RViz. |
| [`src/anda_sim/config/`](src/anda_sim/config/) | Configuración de RViz. |
| [`docs/integracion-gafas.md`](docs/integracion-gafas.md) | Propuesta para conectar sensores de unas gafas reales. |
| [`docs/evaluacion-fase-2.md`](docs/evaluacion-fase-2.md) | Escenarios, resultados y límites medidos de la fase 2. |
| [`AGENTS.md`](AGENTS.md) | Instrucciones para trabajar en el repositorio. |
