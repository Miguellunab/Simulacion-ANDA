# ANDA · Marcas de paso en el suelo

ROS 2 Jazzy simula la pose y las cámaras de unas gafas. RViz muestra la escena desde fuera y desde la perspectiva de la persona.

## Abrir y caminar

Cierra la instancia anterior con **Ctrl+C**. Desde Fedora o desde una sesión del contenedor:

```bash
ros2 launch anda_sim suelo.launch.py
ros2 launch anda_sim suelo.launch.py escenario:=exterior
```

Usa uno de los dos comandos. El primero abre la casa. El segundo abre directamente el parque. También puedes cambiar en vivo entre **Interior · Casa** y **Exterior · Parque** desde **ANDA · Movimiento**.

- En la **casa**, el piso es de porcelanato claro y puedes rodear el tabique blanco o moverte entre los muebles.
- En el **parque**, el sendero se divide en dos brazos entre césped, árboles, una roca, una banca, una caja y bolardos.
- Con **ANDA · Movimiento** activo, usa **W/S** para avanzar o retroceder y **A/D** para desplazarte a izquierda o derecha respecto a la mirada. Al girar, **W** avanza hacia el nuevo rumbo. Puedes mantener una tecla, combinar dos para caminar en diagonal y salir al césped. Las paredes y los objetos frenan el avance y permiten deslizarte junto al borde al acercarte en diagonal. **Volver al inicio** recupera la pose inicial del escenario.
- En **RViz → Vista de las gafas** ves lo que tendría delante la persona. Usa los deslizadores de **Altura de las gafas**, **Mirar hacia abajo** y **Girar la mirada**. El giro va de **−180° a +180°** para poder mirar hacia atrás. Los tramos visibles cambian según lo que observa la cámara. Con **Seguimiento activo** desmarcado, las marcas expiran.

Las marcas se recalculan al caminar o al girar la cabeza. En ambos escenarios, `lineas.py` busca una franja continua de piso visible delante de las gafas y dibuja marcas transversales dentro de ella. En la sala puedes girar hacia los lados o hacia atrás para ver marcas nuevas sobre el piso libre. Al acercarte a una pared o un mueble, la franja acaba en el último piso confirmado. En el parque, el césped estrecha la franja a lo ancho del sendero. Desde el centro de un tramo recto, girar hacia el césped hace desaparecer las marcas. Si miras hacia atrás por el sendero, vuelven a aparecer.

Cada launch separa su cámara, TF y marcadores en un dominio de ROS propio. La terminal imprime el número. Para inspeccionar esa sesión desde otra terminal, usa el dominio indicado. Por ejemplo, si imprime `ROS_DOMAIN_ID=40`:

```bash
ROS_DOMAIN_ID=40 ros2 topic list
ROS_DOMAIN_ID=40 ros2 topic echo /anda/lineas --once --field points
```

También puedes fijar el dominio con `dominio_ros:=40` al arrancar. El panel y RViz lo reciben automáticamente.

## Qué puedes modificar

| Archivo | Qué controla |
| --- | --- |
| [mundos.py](anda_sim/mundos.py) | Dimensiones, colores, muebles y obstáculos. El sendero exterior usa una huella de pavimento común para la malla de RViz y la cámara. |
| [recorridos.py](anda_sim/recorridos.py) | Curvas que definen la forma del sendero exterior. |
| [movimiento.py](anda_sim/movimiento.py) | Movimiento relativo a la mirada y colisiones con las cajas y el perímetro del escenario. |
| [escena.py](anda_sim/escena.py) | Pose, RGB, calibración, impactos de rayos y clases simuladas. |
| [lineas.py](anda_sim/lineas.py) | Calcula las marcas a partir de la nube etiquetada y de la pose de las gafas. |
| [suelo.rviz](config/suelo.rviz) | Tópicos y vistas que muestra RViz. |

Para recompilar desde tu sesión `ros2` dentro del contenedor:

```bash
cd "$HOME/Documentos/ROS 2"
colcon build --symlink-install --packages-select anda_sim
source install/setup.bash
```

Puedes revisar los nodos por terminal agregando `rviz:=false` al launch. El panel envía la dirección de marcha a `/anda/movimiento` y el nodo de escena aplica las colisiones antes de actualizar la pose. Se puede pisar el césped y las marcas aparecen sobre el piso que la cámara clasifica como caminable. La escena es plana y el recorte usa observaciones recientes. Las zonas ocultas o no observadas pueden dejar tramos vacíos.

## Cómo conectar la percepción real a ROS

El nodo de líneas recibe estas dos entradas.

| Tópico actual | Entrada equivalente en las gafas |
| --- | --- |
| `/anda/sensor/nube` | Nube 3D (`sensor_msgs/PointCloud2`) con `x,y,z,rgb,label` y sello de captura. Clases de la práctica: piso permitido 1, césped 2, pared 3, obstáculo 4. Una observación desconocida tampoco habilita marcas. |
| `/tf` | Pose Carina transformada de los ejes OpenGL del SDK a los ejes ROS y extrínsecos de las cámaras. El nodo consulta la transformación a `odom` al tiempo de captura y proyecta el eje óptico de la cámara sobre el piso. |

### 1. Publicar y registrar sensores

Un nodo puente en C++ puede leer la pose Carina y las imágenes estéreo desde el SDK de VITURE. Publica las dos imágenes en mono, la frontal en RGB y el `CameraInfo` correspondiente a cada una. Comprueba si el SDK entrega los parámetros de calibración utilizables. Si no, estima intrínsecos, extrínsecos y rectificación y valida la reproyección entre cámaras. Registra pose, imágenes, calibración y TF con `rosbag2` para poder repetir la misma prueba.

Las cámaras estéreo y la cámara frontal tienen flujos distintos. Antes de fusionarlos, mide desfase y cadencia con capturas reales, preserva los sellos originales y armoniza los relojes con ROS. El SDK documenta la pose y el acceso a fotogramas. La cobertura y la calidad de la profundidad densa para estos recorridos se tienen que medir en el hardware. [SDK de VITURE](https://www.viture.com/developer/glasses-sdk/glasses) · [rosbag2](https://github.com/ros2/rosbag2)

### 2. Combinar máscara RGB y profundidad

Empieza con un nodo de segmentación preentrenado para evaluar si distingue piso, sendero, césped y obstáculos en capturas propias. La salida es una máscara por píxel, por ejemplo `sensor_msgs/Image` en `mono8` con un ID de clase por píxel. `cv_bridge` permite intercambiar imágenes entre ROS y OpenCV. Un modelo como SegFormer sirve como referencia de investigación, sujeto a su licencia. [SegFormer](https://github.com/NVlabs/SegFormer)

Con estéreo sincronizado y calibrado, `stereo_image_proc` puede dar disparidad y nube. Proyecta los puntos al plano de imagen de la RGB con los extrínsecos, atribuye la clase de la máscara y lleva los puntos a `odom` al tiempo de captura. La geometría confirma el piso y detecta alturas u oclusiones. La máscara RGB ayuda a distinguir superficies que pueden compartir el mismo plano. Un punto sin profundidad válida o con semántica incierta no confirma piso. [ROS Image Pipeline](https://github.com/ros-perception/image_pipeline) · [Ejemplo de segmentación y nube registrada en Nav2](https://docs.nav2.org/jazzy/tutorials/general_tutorials/navigation2_with_semantic_segmentation/navigation2_with_semantic_segmentation/)

Antes de entrenar, mide cuántas veces el modelo pinta césped, una pared o un obstáculo como suelo permitido. Si falla de forma repetida con porcelanato brillante, sombras o un tipo de sendero, etiqueta capturas de esas condiciones y ajusta el modelo preentrenado. Divide por lugares o recorridos completos al evaluar para no mezclar tomas casi idénticas entre entrenamiento y prueba. Mide también latencia y el error en centímetros al registrar la máscara sobre la geometría.

### 3. Generar marcas del área transitable

`lineas.py` convierte el piso confirmado y los obstáculos en una rejilla de 16 cm alineada con la posición y el rumbo de la mirada. Busca el primer tramo cerca del eje de la cámara y sigue los tramos que se solapan entre filas. Publica hasta una marca cada 64 cm de profundidad. Para dibujar sobre una celda exige piso también alrededor, así el grosor de las marcas queda dentro de la zona observada. El cálculo actual supone piso plano y puede omitir marcas cerca de una pared si queda poco piso visible.

La primera prueba con las gafas puede quedarse en RViz: pose real, máscara RGB y nube alineadas al mover la cabeza. Después, el renderizador XR dibujará las marcas 3D por ojo con la pose de visualización.
