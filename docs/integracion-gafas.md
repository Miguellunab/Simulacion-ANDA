# Integración con gafas reales

Esta guía describe cómo sustituir la cámara sintética por pose, imágenes y profundidad de unas gafas VITURE para probar el [nodo de marcas](../src/anda_sim/anda_sim/lineas.py).

El adaptador puede alimentar directamente el nodo de líneas con estos mensajes.

| Tópico actual | Entrada equivalente en las gafas |
| --- | --- |
| `/anda/sensor/nube` | Nube 3D (`sensor_msgs/PointCloud2`) en metros con `x,y,z` de tipo `float32`, RGB empaquetado como `uint32` o en bits de un `float32`, marco óptico y sello de captura. Usa QoS SensorData. El campo opcional `pixel` de tipo `uint32` permite evaluar contra máscaras de referencia sincronizadas. En un ensayo solo geométrico, desactiva `filtro_verde` y `exigir_cesped` para omitir RGB. |
| `/anda/sensor/pose_captura` | Opción directa y fiable. Publica un `geometry_msgs/TransformStamped` desde `odom` hasta el marco óptico, con el sello exacto de la nube. Facilita la asociación cuando los flujos se entregan en orden distinto. |
| `/tf` | Alternativa para la pose Carina transformada de los ejes OpenGL del SDK a los ejes ROS y extrínsecos de las cámaras. El nodo consulta la transformación a `odom` al tiempo de captura. Orienta `odom` con +Z aproximadamente opuesto a la gravedad y publica el eje óptico según ROS, con +Z hacia delante. |
| `/anda/reinicio_seguimiento` | Sello `builtin_interfaces/Time` del cambio de sesión o de la pérdida explícita de seguimiento. El nodo de líneas borra los anclajes y descarta nubes capturadas antes de ese sello. |

La nube ideal y las etiquetas de referencia son tópicos del simulador. El adaptador de las gafas produce observaciones para el modo Percepción. Para medir el error absoluto de posición y orientación con hardware hace falta una referencia externa calibrada.

### 1. Publicar y registrar sensores

Un nodo puente en C++ puede leer la pose Carina y las imágenes estéreo desde el SDK de VITURE. Publica las dos imágenes en mono, la frontal en RGB y el `CameraInfo` correspondiente a cada una. Comprueba si el SDK entrega los parámetros de calibración utilizables. Si no, estima intrínsecos, extrínsecos y rectificación y valida la reproyección entre cámaras. Registra pose, imágenes, calibración y TF con `rosbag2` para poder repetir la misma prueba.

Las cámaras estéreo y la cámara frontal tienen flujos distintos. Antes de fusionarlos, mide desfase y cadencia con capturas reales, preserva los sellos originales y armoniza los relojes con ROS. El SDK documenta la pose y el acceso a fotogramas. La cobertura y la calidad de la profundidad densa para estos recorridos se tienen que medir en el hardware. [SDK de VITURE](https://www.viture.com/developer/glasses-sdk/glasses) · [rosbag2](https://github.com/ros2/rosbag2)

### 2. Combinar máscara RGB y profundidad

La fase 2C añade en [`percepcion_2c.py`](../src/anda_sim/anda_sim/percepcion_2c.py) la estimación guiada por gravedad, filtro de coherencia óptica calculado directamente sobre `(x/z, y/z)` de la nube (sin requerir el campo opcional `pixel` ni `CameraInfo`), autocalibración del ruido de profundidad y detección de escalones bajos por media celular, por lo que sigue siendo compatible directamente con las nubes de unas VITURE Luma Ultra.

La fase 2B y la 2C ajustan un plano base orientado por la gravedad, validan rampas ascendentes por contacto observado e identifica zonas ambiguas entre suelo y obstáculos. La configuración incorpora la altura de montaje esperada. Un experimento posterior puede sustituir ese veto por segmentación semántica y medir cuánto mejora el reconocimiento de piso, césped y obstáculos en capturas propias. La salida sería una máscara por píxel, por ejemplo `sensor_msgs/Image` en `mono8`. Un modelo como SegFormer sirve como referencia de investigación, sujeto a su licencia. [SegFormer](https://github.com/NVlabs/SegFormer)

Con estéreo sincronizado y calibrado, `stereo_image_proc` puede dar disparidad y nube. Para registrar la RGB, reproyecta los puntos con los extrínsecos, empaqueta el color y conserva el sello de adquisición y el marco óptico. La fusión con una máscara semántica podría incorporarse en `percepcion.py` antes de generar el corredor. Un punto sin profundidad válida o con semántica incierta se considera insuficiente para confirmar suelo. [ROS Image Pipeline](https://github.com/ros-perception/image_pipeline) · [Ejemplo de segmentación y nube registrada en Nav2](https://docs.nav2.org/jazzy/tutorials/general_tutorials/navigation2_with_semantic_segmentation/navigation2_with_semantic_segmentation/)

Antes de entrenar, mide cuántas veces el modelo pinta césped, una pared o un obstáculo como suelo permitido. Si falla de forma repetida con porcelanato brillante, sombras o un tipo de sendero, etiqueta capturas de esas condiciones y ajusta el modelo preentrenado. Divide por lugares o recorridos completos al evaluar para no mezclar tomas casi idénticas entre entrenamiento y prueba. Mide también latencia y el error en centímetros al registrar la máscara sobre la geometría.

### 3. Generar marcas del área transitable

`corredor.py` (perceptor `codex`, celdas de 16 cm) y `memoria.py` (perceptor `fase2c`, celdas de 12 cm con `MemoriaEspacial6DoF` en `odom`) convierten el piso confirmado y los obstáculos en una rejilla local. Buscan un paso continuo desde la posición estimada y conservan la distinción entre suelo, ocupación y falta de evidencia. Proponen marcas cada 64 cm por defecto y ajustan su ancho al piso confirmado y a la continuidad de alturas, acotado al horizonte resoluble estimado.

El modo anclado conserva en `odom` las marcas aceptadas y usa una ventana móvil de la misma rejilla para añadir otras. Al retroceder vuelve a poblar las filas que la cámara confirma cerca del usuario. Un desplazamiento lateral puede activar la búsqueda de un corredor paralelo. Estima la dirección con el desplazamiento de las últimas poses, la geometría del corredor y el eje óptico. La fuente puede elegirse desde Qt. El renderizador sigue usando la pose de presentación de la cabeza.

La primera prueba con las gafas puede hacerse en RViz moviendo la cabeza y comprobando la alineación de la pose, la máscara RGB y la nube. Las marcas se publican en `/anda/lineas` como `MarkerArray` con alfa individual. Para llevarlas luego a las gafas, el renderizador XR debe reproyectar los extremos desde `odom` usando la pose y la proyección de cada ojo al tiempo de visualización, con las correspondientes pruebas de oclusión y recorte. El visor simulado es monocular y usa 52° como diagonal de una apertura de aspecto 16:10. La proyección de cada ojo, los extrínsecos, la distorsión y la transmisión del entorno se deben verificar en el dispositivo. [Especificaciones VITURE Luma Ultra](https://www.viture.com/en-US/academy/xr-glasses/luma-series)

### Visor independiente para Fedora

La [guía VITURE para Fedora](viture-camera-renderer.md) describe la captura
frontal UVC y el visor de sólo líneas, con un puente de `/anda/lineas` y TF.
