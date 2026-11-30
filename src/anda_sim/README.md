# Paquete `anda_sim`

El paquete simula la pose y la cámara de unas gafas en ROS 2 Jazzy. Consulta el arranque y los controles en el [README principal](../../README.md).

## Cómo funciona

El panel envía la dirección de marcha a `/anda/movimiento`. La escena calcula las colisiones a partir de la posición de la persona. El balanceo de la cabeza se basa en la distancia recorrida y disminuye cuando la persona se detiene. El temblor puede seguir activo en reposo. La escena publica el TF de la cámara con esos desplazamientos y ángulos, y publica `anda_rumbo` al tiempo de captura con la posición y el rumbo nominales.

Los dos modos usan la nube etiquetada de `/anda/sensor/nube` y el mismo trazado de corredor. La rejilla de 16 cm selecciona filas contiguas de suelo confirmado y propone marcas transversales cada 64 cm. En la casa, las marcas se ajustan al piso visible alrededor de paredes y muebles. En el parque, el césped estrecha las marcas a lo ancho del sendero.

- **Dinámico** vuelve a calcular extremos con el origen y la dirección de la cámara en cada captura.
- **Anclado** fija una rejilla en `odom` para el trayecto. La ventana de búsqueda se desplaza por múltiplos de la rejilla tanto al avanzar como al retroceder. Las filas que vuelven a quedar por delante se pueden poblar si una captura reciente confirma el suelo. Una separación lateral de 64 cm permite proponer un corredor paralelo con el mismo rumbo y la misma fase longitudinal. Las marcas que encajan conservan sus coordenadas y las que cambian usan el fundido.

El giro compara el rumbo nominal con el del trayecto. La confirmación acumula tiempo sobre 20°. Entre ese umbral y la zona muerta la confirmación se pausa. Volver a la zona muerta o invertir el sentido del giro reinicia la cuenta. Tras confirmar un corredor nuevo, se escalonan la aparición y el desvanecimiento de las marcas.

El cálculo supone piso plano. Una marca ya confirmada puede quedar fuera de la cámara y persistir en el mundo. La evidencia de superficies no transitables en su huella o acceso la invalida de inmediato. El aviso de reinicio, cambio de escena o pérdida explícita de seguimiento en `/anda/reinicio_seguimiento` limpia los anclajes al recibirse. Si dejan de llegar capturas utilizables, el límite de vigencia es 350 ms desde la última captura válida.

## Primera persona

`/anda/sim/gafas/image_raw` muestra una vista monocular con 96° horizontales de entorno por defecto. La detección conserva la cámara sintética de aproximadamente 83° horizontales y 55° verticales en `/anda/sim/camara/image_raw`. La apertura de las pantallas se calcula aparte como 52° diagonales a 16:10, unos 45° horizontales y 29° verticales. El renderizador dibuja las marcas sobre los impactos visibles de los rayos con el piso dentro de esa apertura. Un marco cian opaco de 2 píxeles delimita el área de proyección y se puede ocultar desde el panel.

Las marcas son rojas y tienen 6,7 cm de grosor en el suelo. La casa usa paredes gris azulado y juntas de piso más oscuras para distinguir las superficies en la cámara y en RViz.

## Imagen de una cámara real

`camara.launch.py` ejecuta un nodo que recibe `sensor_msgs/Image` en `/anda/camara/image_raw` (`rgb8` o `bgr8`) y publica `/anda/camara/marcas` en `rgb8` y `/anda/camara/mascara_piso` en `mono8` con el encabezado original. La máscara vale 255 para los píxeles aceptados y 0 para el resto. Los tres tópicos usan QoS Best Effort. El servicio `/anda/camara/tomar_referencia` de tipo `std_srvs/srv/Trigger` permite iniciar otro anclaje y otro origen de odometría en el encuadre actual.

`piso_rgb.py` combina crominancia, luminosidad mínima y contraste local para excluir posibles oclusiones. El recuadro inicia el anclaje cuando hay piso y textura. `anclaje_visual.py` sigue esquinas con flujo óptico bidireccional y RANSAC. Cada 500 ms se inspecciona una rejilla métrica del piso visible y se actualiza el soporte para seguir puntos. El modo radial usa `radial_camara.py` para convertir el eje frontal de la pose en tangentes y el modo `corredor` conserva las marcas que genera `mapa_marcas.py`. Ambos reproyectan las marcas con la homografía actual y recortan toda su huella con la máscara del fotograma.

`odometria_visual.py` lleva los puntos de seguimiento al plano métrico inicial y estima posición y orientación con PnP. Publica `nav_msgs/Odometry` en `/anda/camara/odom` y TF entre `anda_odom_visual` y `anda_camara_visual_optica`, con el sello de la imagen. El origen está en el piso debajo de la cámara inicial. Las velocidades se calculan entre poses consecutivas válidas y las covarianzas publicadas son heurísticas. La escala y la precisión dependen de `altura_m`, `inclinacion_deg` y `fov_horizontal_deg`. Si se pierde la pose, se suspenden las actualizaciones de odometría hasta recuperarla.

Tras perder el seguimiento, el nodo oculta las marcas y busca reconocer con ORB el encuadre inicial o hasta tres vistas intermedias del mismo piso. El anclaje se conserva durante la sesión y se reinicia al usar el botón de reinicio o cambiar la resolución. La precisión depende de las características visibles y la calibración inicial. [Captura USB, ajuste radial y límites del detector](../../docs/camara-usb.md)

## Geometría radial experimental

`radial.py` recibe posición y mirada en un marco métrico con suelo en `z = 0`. Emite extremos y punto de tangencia con un ID por circunferencia. `visor_radial.py` usa esa API con una pose simulada y dibuja en una vista cenital. El banco se ejecuta mediante `ros2 run anda_sim radial_demo` y el render se actualiza por eventos de Qt. [Geometría, verificación y fases de integración](../../docs/malla-radial.md)

## Diagnóstico

Agrega `rviz:=false` al launch para ejecutar los nodos sin la interfaz gráfica. Cada ejecución separa su cámara, TF y marcadores en un dominio ROS propio. Para inspeccionar una sesión desde otra terminal, usa el dominio indicado al arrancar. Si imprime `ROS_DOMAIN_ID=40`, ejecuta los siguientes comandos.

```bash
ROS_DOMAIN_ID=40 ros2 topic list
ROS_DOMAIN_ID=40 ros2 topic echo /anda/lineas --once --field markers
ROS_DOMAIN_ID=40 ros2 param set /anda_lineas modo dinamico
```

También puedes fijar el dominio con `dominio_ros:=40` al arrancar. El panel y RViz lo reciben automáticamente.

`/anda/lineas` publica un `visualization_msgs/MarkerArray` con ID y opacidad por marca. Cada publicación incluye las marcas visibles y las acciones de borrado pendientes para RViz.

Las pruebas de anclaje y proyección se ejecutan con `colcon test --packages-select anda_sim`.

## Qué puedes modificar

| Archivo | Qué controla |
| --- | --- |
| [mundos.py](anda_sim/mundos.py) | Dimensiones, colores, muebles y obstáculos. El sendero exterior usa una huella de pavimento común para la malla de RViz y la cámara. |
| [recorridos.py](anda_sim/recorridos.py) | Curvas que definen la forma del sendero exterior. |
| [movimiento.py](anda_sim/movimiento.py) | Movimiento relativo a la mirada y colisiones con las cajas y el perímetro del escenario. |
| [controles.py](anda_sim/controles.py) | Panel de movimiento, cabeza, anclaje y vista. |
| [escena.py](anda_sim/escena.py) | Pose, RGB, calibración, impactos de rayos y clases simuladas. |
| [corredor.py](anda_sim/corredor.py) | Detección del corredor y propuesta de marcas. |
| [anclaje.py](anda_sim/anclaje.py) | Trayecto en coordenadas del mundo, histéresis y transiciones. |
| [lineas.py](anda_sim/lineas.py) | Sincronización de nube y TF, modo activo y publicación de marcas. |
| [proyeccion.py](anda_sim/proyeccion.py) | Óptica y composición del POV de las gafas. |
| [suelo.launch.py](launch/suelo.launch.py) | Inicio de los nodos, argumentos y aislamiento del dominio ROS. |
| [suelo.rviz](config/suelo.rviz) | Tópicos y vistas que muestra RViz. |

La guía de integración describe los mensajes y las transformaciones necesarios para probar el nodo de marcas con sensores reales. [Integración con gafas](../../docs/integracion-gafas.md)
