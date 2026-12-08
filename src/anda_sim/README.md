# Paquete `anda_sim`

El paquete simula marcha, sensores y proyección de unas gafas en ROS 2 Jazzy. El [README principal](../../README.md) describe los controles y la referencia de fase 1.

## Flujo de observación

1. `escena.py` aplica marcha, colisiones, oscilación y temblor. Intersecta cada rayo con la primera superficie visible y genera RGB, XYZ y etiquetas de referencia.
2. En **Percepción**, `sensores.py` degrada las observaciones y `escena.py` publica XYZ y RGB en `/anda/sensor/nube`. La nube lleva un índice `pixel` que solo permite asociar la predicción con la referencia. En **Ideal**, el simulador publica XYZ, RGB y `label` por el canal de pruebas `/anda/sim/ideal/nube`, con 10 Hz, pose exacta y entrega directa. El camuflaje modifica la apariencia del parque en ambos modos.
3. `lineas.py` asocia la pose óptica estimada de `/anda/sensor/pose_captura` con la nube por sello y marco. También admite adaptadores que publican TF en `odom` al tiempo de adquisición.
4. En **Percepción**, `lineas.py` permite alternar mediante el parámetro `perceptor` entre:
   - **`basico_v1`** (predeterminado en Fase 2D): `basico_v1.py` implementa el **Modo de asistencia básica V1** (`MotorBasicoV1`): ajuste rápido de suelo plano con bloqueo temporal y fallback por histograma 1D, segmentación en celdas de 16 cm con detección de obstáculos y escalones bajos sin búsqueda de rampas, `MemoriaLigeraV1` (rejilla rodante compacta 64×64 de 16 cm con TTL estricto y despeje rápido), `RumboV1` (sin realimentación del corredor anterior ni giro ante marcha diagonal/lateral/retroceso) y `AnclajeBasicoV1` (corredor frontal sencillo con invarianza de longitud e IDs, histéresis asimétrica ante obstáculos y respuesta rápida al giro).
   - **`fase2c`**: `percepcion_2c.py` estima el plano base con histograma guiado por gravedad y Huber-IRLS regularizado, autocalibra el ruido vertical $\sigma(r)$ y el horizonte resoluble desde los residuos, extiende rampas/descansos por contacto y continuidad, aplica filtro óptico 4-conectado sobre `(x/z, y/z)` (sin depender de `pixel`) contra *flying pixels* y detecta escalones bajos por media celular en 12 cm. `memoria.py` aporta `MemoriaEspacial6DoF` (112×112 celdas de 12 cm) junto con un trazador adaptativo por programación dinámica.
   - **`codex`**: `percepcion.py` (RANSAC de 96 tripletas con soporte y pendiente acotada) y `corredor.py` (rejilla de 16 cm), conservando exactamente la implementación de fase 2B para comparación directa.
5. Optimizaciones transversales de Fase 2D: lectura zero-copy `np.frombuffer` de `PointCloud2` en `lineas.py`, transformación de puntos con producto matricial BLAS (`@`) en lugar de `np.einsum` sobre tipos mixtos, caché de parámetros ROS por callback en `lineas.py` y `escena.py`, publicación bajo demanda (cuando hay suscriptores) en tópicos de diagnóstico/imagen, y recorte previo de rayos por signo/rango en `VistaGafas.componer`.
5. La opción **Exigir evidencia de césped** requiere puntos verdes coplanares para habilitar el suelo del sendero. El canal Ideal mantiene su trazado de referencia.
6. `anda_evaluacion` cruza `/anda/sim/referencia/etiquetas` con `/anda/percepcion/prediccion` por sello y píxel. La referencia conserva los impactos originales, incluso los eliminados por el modelo de pérdida.

Los modos **Dinámico** y **Anclado** comparten percepción y estilo. El primero calcula los extremos en cada captura. El segundo fija la fase de las filas en `odom` y revalida cada huella. Una marca conserva su ID y sus extremos mientras encajan en el corredor observado. Con la fuente automática, el anclaje estima el rumbo mediante desplazamiento de las últimas poses ópticas, geometría reciente y, cuando falta evidencia, dirección óptica. El modo dinámico automático usa la mirada. La dirección de marcha de la escena se puede separar de la cámara desde Qt y queda fuera de las entradas del planificador.

El giro suma intervalos de captura útiles descontando pausas de evidencia y reiniciando el progreso tras huecos largos o inversiones. Las animaciones se programan en el tiempo de presentación. El corredor activo y el conjunto saliente tienen presupuestos independientes del tamaño elegido en Qt durante el fundido. La evidencia de bloqueo puede retirar una marca de inmediato. Una captura sin suelo disponible retira la observación. El límite de vigencia inicial es de 350 ms desde la captura, por lo que una cámara a 2 Hz puede provocar apagados entre capturas.

## Relojes, pose y fallos

- La pose real se publica de forma continua en `anda_mundo_real → glasses_link_real → glasses_optical_real`. El marco real se visualiza junto a `odom` con alineación nominal en el origen.
- La entrada de planificación usa la pose óptica estimada en `odom`; el planificador estima el rumbo a partir de sus observaciones. En modo Percepción, un desfase positivo de 180 ms toma la pose de 180 ms antes mediante interpolación, y la publica asociada al sello actual de la cámara. Simula una asociación de relojes incorrecta. La latencia de entrega conserva el sello original y encola nube, RGB y TF de captura.
- El ruido gaussiano se agrega en distancia a lo largo de cada rayo. Las pérdidas de puntos son independientes y usan la semilla de `/anda_escena` (42 por defecto). La deriva es lineal en el eje X de `odom` y los sesgos de orientación se expresan en grados.
- Un ciclo de fallo alterna un intervalo activo con la duración del apagón. Durante el apagón se interrumpen la entrega y la producción de capturas, y se descartan las pendientes. El simulador anuncia el inicio del apagón con el sello del corte y retira las marcas y la pose de presentación estimada. Con un adaptador que solo interrumpe los mensajes, se aplica la caducidad por falta de observación. Cambiar la configuración de sensores, la cámara, el escenario o el seguimiento manual abre una sesión en `/anda/reinicio_seguimiento`, vacía las colas y reinicia la deriva y el generador aleatorio. El botón **Volver al inicio** también restaura la pose de partida.
- El canal fiable de pose de captura y la nube conservan marco y sello de adquisición. El consumidor toma la captura vigente más reciente cuya pose está disponible. Para un adaptador que solo publica TF conserva la consulta por el sello exacto. La espera máxima es de 150 ms desde que llega la nube y está limitada por la caducidad. La proyección actualiza internamente la pose de presentación a unos 30 Hz cuando hay seguimiento. Eso permite distinguir el error al registrar una captura del que se ve al presentar la marca varios instantes después.

## Visualización y evaluación

`/anda/sim/gafas/image_raw` combina un fondo monocular de 96° horizontales por defecto, desde la pose real, con marcas de color configurado reproyectadas usando la pose estimada. El marco cian delimita una abertura de 52° diagonales a 16:10 con los ajustes iniciales. El renderizador compone marcas dentro de la abertura. La oclusión opcional compara profundidad de escena y marca por píxel, con 4,5 cm de margen en distancia radial. La auditoría mide todas las marcas emitidas, también las situadas detrás de objetos o fuera de la abertura. En RViz, `/anda/lineas` publica las marcas nominales en `odom`, con una elevación de dibujo de 1,2 cm para separarlas de la malla.

| Tópico de diagnóstico | Contenido JSON |
| --- | --- |
| `/anda/evaluacion/suelo` | Precisión, recuperación de suelo observado y total, IoU, número de puntos recibidos y falsos positivos por clase real. |
| `/anda/evaluacion/lineas` | Estado, edad al recibir, tiempo de cálculo, latencia captura–publicación, descartes por vigencia o TF, fuente de pose y rumbo, tramos de suelo, puntos desconocidos y cantidad de marcas. |
| `/anda/evaluacion/sensor` | Error real–estimado y estado de seguimiento. Auditoría de la huella física, muestras en desnivel, error de registro, altura sobre la superficie real local, salto y desplazamiento desde la aparición del ID. |

Con `rviz:=false`, el launch ejecuta los nodos en modo laboratorio. Puedes fijar el dominio con `dominio_ros:=40` o usar el que imprima el launch.

```bash
ROS_DOMAIN_ID=40 ros2 topic list --no-daemon
ROS_DOMAIN_ID=40 ros2 topic echo /anda/evaluacion/suelo std_msgs/msg/String --once
ROS_DOMAIN_ID=40 ros2 topic echo /anda/evaluacion/lineas std_msgs/msg/String --once
ROS_DOMAIN_ID=40 ros2 topic echo /anda/evaluacion/sensor std_msgs/msg/String --once
colcon test --packages-select anda_sim
```

Consulta la [evaluación de fase 2D](../../docs/evaluacion-fase-2d.md), la [evaluación comparativa de fase 2C](../../docs/evaluacion-fase-2c.md), la [evaluación de fase 2B](../../docs/evaluacion-fase-2b.md) y el [contrato para gafas reales](../../docs/integracion-gafas.md).

### Salida independiente en VITURE

El visor de `tools/viture` conserva la geometría de `/anda/lineas` en `odom`
y la proyecta con la última pose de `glasses_link`. El puente ROS se ejecuta
junto a Jazzy y envía dos flujos locales. El proceso gráfico se ejecuta en la
sesión Wayland del host. Consulta el
[contrato y la calibración por ojo](../../docs/viture-camera-renderer.md).
