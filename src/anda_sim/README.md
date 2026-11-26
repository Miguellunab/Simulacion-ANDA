# Paquete `anda_sim`

El paquete simula la pose y la cámara de unas gafas en ROS 2 Jazzy. Consulta el arranque y los controles en el [README principal](../../README.md).

## Cómo funciona

El panel envía la dirección de marcha a `/anda/movimiento`. El nodo de escena aplica las colisiones, actualiza la pose y publica una nube etiquetada en `/anda/sensor/nube`. `lineas.py` usa esa nube y TF para trazar marcas en una franja continua de piso visible delante de las gafas. RViz muestra el resultado desde fuera y en **Vista de las gafas**.

En la casa, las marcas se ajustan al piso visible alrededor de paredes y muebles. En el parque, el césped estrecha las marcas a lo ancho del sendero. Desde el centro de un tramo recto, girar hacia el césped hace desaparecer las marcas. Al mirar atrás por el sendero, vuelven a aparecer.

El cálculo supone piso plano. Las áreas ocultas o sin observaciones pueden dejar tramos vacíos. Si desmarcas **Seguimiento activo** en el panel, las marcas expiran.

## Diagnóstico

Agrega `rviz:=false` al launch para ejecutar los nodos sin la interfaz gráfica. Cada ejecución separa su cámara, TF y marcadores en un dominio ROS propio. Para inspeccionar una sesión desde otra terminal, usa el dominio indicado al arrancar. Si imprime `ROS_DOMAIN_ID=40`, ejecuta los siguientes comandos.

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
| [controles.py](anda_sim/controles.py) | Panel de movimiento y ajustes de la mirada. |
| [escena.py](anda_sim/escena.py) | Pose, RGB, calibración, impactos de rayos y clases simuladas. |
| [lineas.py](anda_sim/lineas.py) | Calcula las marcas a partir de la nube etiquetada y de la pose de las gafas. |
| [suelo.launch.py](launch/suelo.launch.py) | Inicio de los nodos, argumentos y aislamiento del dominio ROS. |
| [suelo.rviz](config/suelo.rviz) | Tópicos y vistas que muestra RViz. |

La guía de integración describe los mensajes y las transformaciones necesarios para probar el nodo de marcas con sensores reales. [Integración con gafas](../../docs/integracion-gafas.md)
