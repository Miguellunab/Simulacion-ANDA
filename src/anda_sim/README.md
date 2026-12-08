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

## Diagnóstico

Agrega `rviz:=false` al launch para ejecutar los nodos sin la interfaz gráfica. Cada ejecución separa su cámara, TF y marcadores en un dominio ROS propio. Para inspeccionar una sesión desde otra terminal, usa el dominio indicado al arrancar. Si imprime `ROS_DOMAIN_ID=40`, ejecuta los siguientes comandos.

```bash
ROS_DOMAIN_ID=40 ros2 topic list
ROS_DOMAIN_ID=40 ros2 topic echo /anda/lineas --once --field markers
ROS_DOMAIN_ID=40 ros2 param set /anda_lineas modo dinamico
```

También puedes fijar el dominio con `dominio_ros:=40` al arrancar. El panel y RViz lo reciben automáticamente.

`/anda/lineas` publica un `visualization_msgs/MarkerArray` con ID y opacidad por marca. Cada publicación incluye las marcas visibles y las acciones de borrado pendientes para RViz.

El visor VITURE incluye un modo local con marcas sintéticas para probar pose y renderizado sin ROS 2. Como alternativa, al iniciar `anda-viture --udp`, `viture_udp:=true` retransmite por UDP los marcadores ROS. Ese nodo captura el primer TF `odom -> glasses_link` como ancla y una señal en `/anda/reinicio_seguimiento` crea una revisión nueva. El destino y puerto se configuran con `viture_host` y `viture_port` en el launch.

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
| [viture_udp.py](anda_sim/viture_udp.py) | Reenvío UDP de `MarkerArray` y ancla TF al UNO Q. |
| [suelo.rviz](config/suelo.rviz) | Tópicos y vistas que muestra RViz. |

La guía de integración describe los mensajes y las transformaciones necesarios para probar el nodo de marcas con sensores reales. [Integración con gafas](../../docs/integracion-gafas.md)
