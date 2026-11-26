# ANDA · Marcas de paso en el suelo

ROS 2 Jazzy simula la pose y las cámaras de unas gafas. RViz muestra la escena desde fuera y desde la perspectiva de la persona.

## Abrir y caminar

Cierra la instancia anterior con **Ctrl+C**. Desde Fedora o desde una sesión del contenedor:

```bash
ros2 launch anda_sim suelo.launch.py
ros2 launch anda_sim suelo.launch.py escenario:=exterior
```

Usa uno de los dos comandos. El primero abre la casa. El segundo abre directamente el parque. También puedes cambiar en vivo entre **Interior · Casa** y **Exterior · Parque** desde **ANDA · Movimiento**.

- En la **casa**, el piso es de porcelanato claro. Las dos rutas curvas rodean un tabique blanco y pasan cerca de sillas y otros muebles.
- En el **parque**, el sendero se divide en dos brazos entre césped, árboles, una roca, una banca, una caja y bolardos.
- Con **ANDA · Movimiento** activo, usa **W/S** para avanzar o retroceder y **A/D** para desplazarte lateralmente. Moverte sigue el rumbo de **Caminar por → Izquierda** o **Derecha**. El giro de la mirada es independiente. Si cambias de rama, la persona se coloca a la misma distancia en la otra ruta.
- En **RViz → Vista de las gafas** ves lo que tendría delante la persona. Usa los deslizadores de **Altura de las gafas**, **Mirar hacia abajo** y **Girar la mirada**. El giro va de **−180° a +180°** para poder mirar hacia atrás. Los tramos visibles cambian según lo que observa la cámara. Con **Seguimiento activo** desmarcado, las marcas expiran.

Los dos brazos dibujan marcas cuando están visibles, aunque solo se elija uno para caminar. Cada marca es perpendicular a la tangente local. En la sala, el tramo útil se ensancha con la distancia y se ajusta a la posición lateral de las gafas. Su anclaje longitudinal se conserva. El recorte por piso aprovecha lo que ve la cámara y excluye paredes, muebles y zonas sin evidencia de suelo. En el parque, cada marca conserva el ancho candidato del sendero. Las dimensiones son valores de demostración.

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
| [recorridos.py](anda_sim/recorridos.py) | Curvas de Bézier, bifurcaciones y marcas candidatas equiespaciadas por longitud de recorrido. |
| [escena.py](anda_sim/escena.py) | Pose, RGB, calibración, impactos de rayos y clases simuladas. |
| [lineas.py](anda_sim/lineas.py) | Recorta las marcas candidatas a celdas con piso observado, considerando el grosor de la línea. |
| [suelo.rviz](config/suelo.rviz) | Tópicos y vistas que muestra RViz. |

Para recompilar desde tu sesión `ros2` dentro del contenedor:

```bash
cd "$HOME/Documentos/ROS 2"
colcon build --symlink-install --packages-select anda_sim
source install/setup.bash
```

Puedes revisar los nodos por terminal agregando `rviz:=false` al launch. Los recorridos y las etiquetas se definen en el simulador. El panel posiciona la cámara directamente y no aplica física de marcha. La escena es plana y el recorte usa observaciones recientes. Las zonas ocultas o no observadas pueden dejar tramos vacíos.

## Cómo conectar la percepción real a ROS

En el simulador, dos entradas ya separan la percepción del dibujo:

| Tópico actual | Entrada equivalente en las gafas |
| --- | --- |
| `/anda/sensor/nube` | Nube 3D (`sensor_msgs/PointCloud2`) con `x,y,z,rgb,label` y sello de captura. Clases de la práctica: piso permitido 1, césped 2, pared 3, obstáculo 4. Una observación desconocida tampoco habilita marcas. |
| `/anda/guias_candidatas` | Marcas de cada corredor, emitidas como pares de puntos en un `Marker.LINE_LIST` en `odom`. La sala usa el espacio de nombres `ancho_adaptable` para ajustar el tramo al punto de vista. El simulador obtiene las marcas de las curvas preparadas. Un planificador futuro las obtendría de corredores libres y, cuando haga falta, de un destino elegido. |
| `/tf` | Pose Carina transformada de los ejes OpenGL del SDK a los ejes ROS y extrínsecos de las cámaras. Un reinicio del origen invalida los anclajes anteriores. |

### 1. Publicar y registrar sensores

Un nodo puente en C++ puede leer la pose Carina y las imágenes estéreo desde el SDK de VITURE. Publica las dos imágenes en mono, la frontal en RGB y el `CameraInfo` correspondiente a cada una. Comprueba si el SDK entrega los parámetros de calibración utilizables. Si no, estima intrínsecos, extrínsecos y rectificación y valida la reproyección entre cámaras. Registra pose, imágenes, calibración y TF con `rosbag2` para poder repetir la misma prueba.

Las cámaras estéreo y la cámara frontal tienen flujos distintos. Antes de fusionarlos, mide desfase y cadencia con capturas reales, preserva los sellos originales y armoniza los relojes con ROS. El SDK documenta la pose y el acceso a fotogramas. La cobertura y la calidad de la profundidad densa para estos recorridos se tienen que medir en el hardware. [SDK de VITURE](https://www.viture.com/developer/glasses-sdk/glasses) · [rosbag2](https://github.com/ros2/rosbag2)

### 2. Combinar máscara RGB y profundidad

Empieza con un nodo de segmentación preentrenado para evaluar si distingue piso, sendero, césped y obstáculos en capturas propias. La salida es una máscara por píxel, por ejemplo `sensor_msgs/Image` en `mono8` con un ID de clase por píxel. `cv_bridge` permite intercambiar imágenes entre ROS y OpenCV. Un modelo como SegFormer sirve como referencia de investigación, sujeto a su licencia. [SegFormer](https://github.com/NVlabs/SegFormer)

Con estéreo sincronizado y calibrado, `stereo_image_proc` puede dar disparidad y nube. Proyecta los puntos al plano de imagen de la RGB con los extrínsecos, atribuye la clase de la máscara y lleva los puntos a `odom` al tiempo de captura. La geometría confirma el piso y detecta alturas u oclusiones. La máscara RGB ayuda a distinguir superficies que pueden compartir el mismo plano. Un punto sin profundidad válida o con semántica incierta no confirma piso. [ROS Image Pipeline](https://github.com/ros-perception/image_pipeline) · [Ejemplo de segmentación y nube registrada en Nav2](https://docs.nav2.org/jazzy/tutorials/general_tutorials/navigation2_with_semantic_segmentation/navigation2_with_semantic_segmentation/)

Antes de entrenar, mide cuántas veces el modelo pinta césped, una pared o un obstáculo como suelo permitido. Si falla de forma repetida con porcelanato brillante, sombras o un tipo de sendero, etiqueta capturas de esas condiciones y ajusta el modelo preentrenado. Divide por lugares o recorridos completos al evaluar para no mezclar tomas casi idénticas entre entrenamiento y prueba. Mide también latencia y el error en centímetros al registrar la máscara sobre la geometría.

### 3. Sacar rutas del área transitable

Convierte el piso confirmado y los obstáculos en una rejilla local. Los bordes del sendero exterior pueden delimitar corredores. En una sala de piso uniforme, las paredes y los muebles delimitan el paso libre, y un destino o criterio de selección decide qué corredores interesa mostrar. Una vez obtenidos los ejes de los corredores, muestrea las curvas por distancia y genera una marca normal a cada eje local. Limita el ancho por el espacio libre y omite las regiones desconocidas. [Representación del entorno en Nav2](https://docs.nav2.org/jazzy/getting_started/navigation_concepts/environmental_representation/)

La primera prueba con las gafas puede quedarse en RViz: pose real, máscara RGB y nube alineadas al mover la cabeza. Después, el renderizador XR dibujará las marcas 3D por ojo con la pose de visualización.
