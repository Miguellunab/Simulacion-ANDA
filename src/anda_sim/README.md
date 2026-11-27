# Paquete `anda_sim`

El paquete simula marcha, sensores y proyección de unas gafas en ROS 2 Jazzy. El [README principal](../../README.md) describe los controles y la referencia de fase 1.

## Flujo de observación

1. `escena.py` aplica marcha, colisiones, oscilación y temblor. Intersecta cada rayo con la primera superficie visible y genera RGB, XYZ y etiquetas de referencia.
2. En **Percepción**, `sensores.py` degrada las observaciones y `escena.py` publica XYZ y RGB en `/anda/sensor/nube`. La nube lleva un índice `pixel` que solo permite asociar la predicción con la referencia. En **Ideal**, el simulador publica XYZ, RGB y `label` por el canal de pruebas `/anda/sim/ideal/nube`, con 10 Hz, pose exacta y entrega directa. El camuflaje modifica la apariencia del parque en ambos modos.
3. `lineas.py` consulta el TF de la cámara en `odom` para el sello de la captura. En Percepción, `percepcion.py` ajusta un plano con RANSAC de semilla fija, hasta 2.048 muestras y 112 hipótesis. La normal debe coincidir con la vertical aproximada de `odom` dentro del ángulo configurado. La distancia vertical admisible entre cámara y plano es de 0,60 a 2,40 m. Se exige extensión en dos direcciones y se favorece el plano más bajo entre candidatos con apoyo suficiente. El ajuste final usa los puntos de apoyo.
4. Los puntos cercanos al plano habilitan piso, sujetos al veto de columnas con evidencia elevada y al filtro RGB por predominio de verde. El resultado es binario, suelo permitido o bloqueado. `corredor.py` sigue una franja continua en una rejilla de 16 cm y exige prueba de piso alrededor de cada marca. El plano estimado permite ajustar la altura de los extremos. La longitud nominal se limita según el corredor, el tamaño de la marca y la evidencia.
5. `anda_evaluacion` es el consumidor de `/anda/sim/referencia/etiquetas` y cruza ese tópico con `/anda/percepcion/prediccion` por sello y píxel. La referencia conserva los impactos originales, incluso los eliminados por el modelo de pérdida.

Los modos **Dinámico** y **Anclado** comparten la percepción y los controles de estilo. El dinámico recalcula los extremos desde la pose óptica de cada captura. El anclado fija una serie de filas en `odom` y usa el marco opcional `anda_rumbo`, también estimado, para distinguir la intención de marcha de la oscilación. Al avanzar o retroceder se repone la serie desde evidencia reciente. Un desplazamiento lateral de 64 cm puede activar un corredor paralelo. La confirmación de un giro acumula tiempo por encima de 20°, se pausa al bajar de ese umbral y se reinicia al volver a la zona muerta o invertir sostenidamente el giro.

La evidencia de bloqueo puede invalidar marcas de inmediato, incluidas las que se están desvaneciendo. Una marca confirmada puede persistir fuera del campo visual mientras haya capturas válidas del corredor. Cuando la observación queda sin suelo o caduca, se retira el anclaje. La vigencia inicial es de 350 ms desde la **captura**. Con 2 Hz las marcas pueden apagarse entre capturas; elevar la vigencia amplía el tiempo durante el que se mantiene una observación.

## Relojes, pose y fallos

- La pose real se publica de forma continua en `anda_mundo_real → glasses_link_real → glasses_optical_real`. El marco real se visualiza junto a `odom` con alineación nominal en el origen.
- La entrada de planificación usa `odom → glasses_link → glasses_optical` y el rumbo estimado. En modo Percepción, un desfase positivo de 180 ms toma la pose de 180 ms antes mediante interpolación, y la publica asociada al sello actual de la cámara. Simula una asociación de relojes incorrecta. La latencia de entrega conserva el sello original y encola nube, RGB y TF de captura.
- El ruido gaussiano se agrega en distancia a lo largo de cada rayo. Las pérdidas de puntos son independientes y usan la semilla de `/anda_escena` (42 por defecto). La deriva es lineal en el eje X de `odom` y los sesgos de orientación se expresan en grados.
- Un ciclo de fallo alterna un intervalo activo con la duración del apagón. Durante el apagón se interrumpen la entrega y la producción de capturas, y se descartan las pendientes. La vista retiene la última pose estimada para mostrar qué ocurre hasta que venzan las marcas. Cambiar la configuración de sensores, la cámara, el escenario o el seguimiento manual abre una sesión en `/anda/reinicio_seguimiento`, vacía las colas y reinicia la deriva y el generador aleatorio. El botón **Volver al inicio** también restaura la pose de partida.
- El TF de adquisición se envía junto con cada nube. El consumidor toma la captura vigente más reciente con TF disponible y espera hasta 150 ms tras recibir una nube que todavía carece de TF. La proyección actualiza internamente la pose de presentación a unos 30 Hz cuando hay seguimiento. Eso permite distinguir el error al registrar una captura del que se ve al presentar la marca varios instantes después.

## Visualización y evaluación

`/anda/sim/gafas/image_raw` combina un fondo monocular de 96° horizontales por defecto, desde la pose real, con marcas de color configurado reproyectadas usando la pose estimada. El marco cian delimita una abertura de 52° diagonales a 16:10 con los ajustes iniciales. El renderizador compone polígonos sobre los rayos dentro de la abertura y prescinde de la clasificación real y de la oclusión del entorno. Así exhibe marcas flotantes y las que terminan sobre obstáculos o césped. En RViz, `/anda/lineas` publica las marcas nominales en `odom`, con una elevación de dibujo de 1,2 cm para separarlas de la malla.

| Tópico de diagnóstico | Contenido JSON |
| --- | --- |
| `/anda/evaluacion/suelo` | Precisión, recuperación de suelo observado y total, IoU, número de puntos recibidos y falsos positivos por clase real. |
| `/anda/evaluacion/lineas` | Estado, edad al recibir, tiempo de cálculo, latencia captura–publicación, descartes por vigencia o TF, y cantidad de marcas. |
| `/anda/evaluacion/sensor` | Error real–estimado y estado de seguimiento. Auditoría de la huella física de las marcas, error de registro, altura, salto entre mediciones y desplazamiento desde la aparición del ID. |

Con `rviz:=false`, el launch ejecuta los nodos en modo laboratorio. Puedes fijar el dominio con `dominio_ros:=40` o usar el que imprima el launch.

```bash
ROS_DOMAIN_ID=40 ros2 topic list --no-daemon
ROS_DOMAIN_ID=40 ros2 topic echo /anda/evaluacion/suelo std_msgs/msg/String --once
ROS_DOMAIN_ID=40 ros2 topic echo /anda/evaluacion/lineas std_msgs/msg/String --once
ROS_DOMAIN_ID=40 ros2 topic echo /anda/evaluacion/sensor std_msgs/msg/String --once
colcon test --packages-select anda_sim
```

Consulta la [evaluación de fase 2](../../docs/evaluacion-fase-2.md) y el [contrato para gafas reales](../../docs/integracion-gafas.md).
