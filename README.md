# ANDA · Simulador de marcas de paso

ANDA simula unas gafas en ROS 2 Jazzy y dibuja marcas sobre el piso transitable. Puedes recorrer una casa o un parque y avanzar sobre marcas fijas en el suelo. Un giro sostenido permite orientar las próximas marcas hacia otro corredor.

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

El comando abre la casa. Para empezar en el parque, ejecuta `ros2 launch anda_sim suelo.launch.py escenario:=exterior`. También puedes cambiar de escenario desde el panel **ANDA · Movimiento**.

## Cámara real

El modo de cámara real genera guías radiales a partir del video RGB y la pose visual. Abre **ANDA · Cámara real** con `ros2 launch anda_sim camara.launch.py`, apunta el recuadro hacia un piso blanco con juntas o textura y pulsa **Tomar referencia del piso**. Las guías se proyectan sobre el plano del piso y se recortan con la máscara del fotograma. Para comparar con el algoritmo anterior de marcas ancladas por corredor, añade `geometria:=corredor` al mismo launch.

Consulta [Cámara USB en Raspberry Pi](docs/camara-usb.md) para arrancar la Logitech C920 y ajustar su altura e inclinación.

## Banco de geometría radial

Ejecuta `ros2 run anda_sim radial_demo --modo malla` después de compilar y cargar el espacio de trabajo. Ajusta la posición, el giro y la inclinación simulados para comprobar las líneas tangentes en una vista cenital. El selector **Vista** permite mostrar solo las líneas o inspeccionar la geometría de referencia. Esta Fase 1 funciona en una ventana independiente. [Diagnóstico, parámetros y plan de integración](docs/malla-radial.md)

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

En **Cabeza**, ajusta la oscilación vertical, lateral y angular durante la marcha y la intensidad y frecuencia del temblor. En **Vista**, ajusta los campos visuales y la opacidad de las marcas rojas. Usa **Mostrar borde de proyección** para mostrar u ocultar el marco cian.

**Vista de las gafas** muestra el entorno desde el punto de vista de la persona en RViz. Solo la región central proyecta marcas. Está modelada con el FOV de 52° anunciado para la VITURE Luma Ultra, interpretado como diagonal. La vista 3D de RViz permite inspeccionar las marcas desde fuera y **Cámara RGB sintética** muestra el sensor. [Especificaciones de VITURE](https://www.viture.com/en-US/academy/xr-glasses/luma-series)

Para iniciar directamente en el modo original, ejecuta `ros2 launch anda_sim suelo.launch.py modo:=dinamico`.

## Estructura

| Ubicación | Contenido |
| --- | --- |
| [`src/anda_sim/`](src/anda_sim/) | Paquete ROS 2, guía técnica y diagnóstico. |
| [`src/anda_sim/anda_sim/`](src/anda_sim/anda_sim/) | Escena sintética, sensor, movimiento y generación de marcas. |
| [`src/anda_sim/launch/`](src/anda_sim/launch/) | Arranque de los nodos y de RViz. |
| [`src/anda_sim/config/`](src/anda_sim/config/) | Configuración de RViz. |
| [`docs/integracion-gafas.md`](docs/integracion-gafas.md) | Propuesta para conectar sensores de unas gafas reales. |
| [`AGENTS.md`](AGENTS.md) | Instrucciones para trabajar en el repositorio. |
