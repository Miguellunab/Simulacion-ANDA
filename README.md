# ANDA · Simulación de rutas y visor VITURE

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

## Percepción estéreo en VITURE (prototipo)

El visor lee el par real de cámaras estéreo Carina (`left0/right0`), busca correspondencias para obtener puntos 3D y empareja cada captura con la pose 6DoF de Carina de su timestamp. Con la gravedad de esa pose estima el plano del suelo; clasifica como obstáculos los puntos elevados y porta el trazado de corredor de la simulación (rejilla de 16 cm y marcas cada 64 cm). Las marcas quedan en coordenadas del mundo, por lo que se estabilizan al mover la cabeza. **Corre directamente en el UNO Q y no necesita ROS 2 ni otro PC.**

Es un prototipo geométrico: el flujo estéreo es gris y no distingue semánticamente césped, pavimento, sombras o superficies brillantes. La calibración inicial de cámaras se comparte desde una unidad Luma Ultra y no está validada en estas gafas; hay que contrastar distancias y orientación físicamente antes de confiar en la colocación de las marcas. En pantalla se muestra el estado del plano de suelo y el conteo de puntos.

Después de reiniciar el UNO Q, conecta las gafas y entra por SSH. El visor usa DRM/KMS para dibujar directamente en la pantalla conectada; no necesita escritorio gráfico, `DISPLAY`, `XAUTHORITY` ni ROS 2. Ejecuta:

```bash
cd /home/arduino/anda_ros2/Simulacion-ANDA-viture
./build/viture-display/anda-viture
```

El visor comprueba el EDID y solo arranca si la VITURE es la única pantalla DRM conectada, para no dibujar accidentalmente en otra pantalla. **Ctrl+C** cierra el visor desde SSH. Para recalibrar sin teclado, escribe `calibrar` (o `r`) en esa misma terminal y pulsa Enter. Para cambiar la altura ocular en caliente, escribe `altura 1.70`; `ayuda` muestra los comandos. La altura predeterminada es 1,65 m; también puedes pasarla al iniciar con `--eye-height 1.70`. Otra calibración se indica con `--calibration /ruta/archivo.json`.

Para reconstruir el ejecutable en el UNO Q:

```bash
cd /home/arduino/anda_ros2/Simulacion-ANDA-viture
cmake -S tools/viture-display -B build/viture-display \
  -DVITURE_SDK_ROOT=/home/arduino/VITURE_XR_Glasses_SDK_for_Linux_arm64 \
  -DANDA_VITURE_USE_DRM=ON
cmake --build build/viture-display -j2
```

La primera vez, habilita el acceso USB de Carina (VID:PID `35ca:1104`). Esta regla persistente permite que el usuario y grupo local `arduino` abran el dispositivo:

```bash
sudo install -m 0644 tools/viture-display/99-viture-glasses.rules \
  /etc/udev/rules.d/99-viture-glasses.rules
sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=usb
```

La regla concede acceso solo al grupo `arduino` y al dispositivo Carina. Si el SDK todavía no puede abrirlo, desconecta y vuelve a conectar las gafas. Después de reiniciar, basta con conectar las gafas y ejecutar el visor por SSH; la regla queda instalada.

Opcionalmente, `anda-viture --udp --port 45454` además recibe marcas de una instancia ROS 2 Jazzy que tenga habilitado `viture_udp:=true`. Ese puente ROS es una entrada adicional; la percepción estéreo local corre en el UNO Q. El formato está en [`docs/protocolo-viture-udp.md`](docs/protocolo-viture-udp.md).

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
| [`tools/viture-display/`](tools/viture-display/) | Percepción estéreo Carina, estimación geométrica del suelo y visor nativo. |
| [`docs/integracion-gafas.md`](docs/integracion-gafas.md) | Estado de la integración física y siguientes etapas. |
| [`AGENTS.md`](AGENTS.md) | Instrucciones para trabajar en el repositorio. |
