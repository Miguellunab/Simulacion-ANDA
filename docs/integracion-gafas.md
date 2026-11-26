# Integración con gafas reales

Esta guía describe cómo sustituir la cámara sintética por pose, imágenes y profundidad de unas gafas VITURE para probar el [nodo de marcas](../src/anda_sim/anda_sim/lineas.py).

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
