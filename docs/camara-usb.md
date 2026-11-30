# Cámara USB en Raspberry Pi

La Logitech C920 se probó en `/dev/video0`. **ANDA · Cámara real** genera guías radiales sobre el piso a partir de los fotogramas RGB y de la pose visual. La captura usa FFmpeg con Video4Linux2 y envía RGB24 a ROS por una tubería local. FFmpeg se ejecuta en el host cuando ROS corre en Docker. La captura no guarda las imágenes.

## Arranque

Compila `anda_sim` siguiendo el README principal. Abre dos terminales con el entorno de ROS y el espacio de trabajo cargados. Usa el mismo `ROS_DOMAIN_ID` para los dos procesos.

En la primera terminal abre el visor.

```bash
ros2 launch anda_sim camara.launch.py altura_m:=1.2 inclinacion_deg:=30.0
```

En la segunda terminal inicia la captura.

```bash
ffmpeg -nostdin -hide_banner -loglevel warning -f v4l2 -input_format yuyv422 \
  -framerate 30 -video_size 320x240 -i /dev/video0 \
  -an -pix_fmt rgb24 -f rawvideo pipe:1 |
  ros2 run anda_sim captura_rgb
```

### En el contenedor de esta Raspberry Pi

Dentro de `anda-simulacion`, los comandos equivalentes arrancan con el espacio de trabajo compilado en `/tmp/anda-workspace`. Ejecuta el primero desde el escritorio y el segundo desde otra terminal en la Pi.

```bash
sudo -n docker exec -e ROS_DOMAIN_ID=40 anda-simulacion bash -c '
source /tmp/anda-workspace/install/setup.sh &&
exec ros2 launch anda_sim camara.launch.py'
```

```bash
ffmpeg -nostdin -hide_banner -loglevel warning -f v4l2 -input_format yuyv422 \
  -framerate 30 -video_size 320x240 -i /dev/video0 \
  -an -pix_fmt rgb24 -f rawvideo pipe:1 |
  sudo -n docker exec -i -e ROS_DOMAIN_ID=40 anda-simulacion bash -c '
  source /tmp/anda-workspace/install/setup.sh &&
  exec ros2 run anda_sim captura_rgb'
```

Si cambia el dispositivo, identifícalo con `v4l2-ctl --list-devices`. Si cambias la resolución, el ancho y alto de FFmpeg deben coincidir con los parámetros `ancho` y `alto` de `captura_rgb`. Cierra la captura que ya esté usando la cámara antes de iniciar otra.

Si la captura está activa en segundo plano como `anda-camara-captura.service`, puedes liberarla con `systemctl --user stop anda-camara-captura`.

## Ajuste y validación

1. Coloca la cámara inicialmente nivelada de lado a lado y con la lente apuntando hacia abajo. Mide la altura desde el piso y la inclinación respecto a la horizontal. Pásalas al launch con `altura_m` e `inclinacion_deg`. Ajusta `fov_horizontal_deg` si conoces el campo visual horizontal calibrado para la resolución usada.
2. Llena el recuadro cian con piso blanco despejado donde se distingan juntas o textura y pulsa **Tomar referencia del piso**. Al obtener una pose válida, el recuadro se oculta y aparecen líneas rojas sobre el piso visible. Avanza y gira despacio para observar cómo se conservan las referencias durante la traslación y luego se ajustan a la mirada.
3. Si el visor indica que se perdió el seguimiento, vuelve al tramo ya observado. Usa **Reiniciar anclaje y odometría aquí** para comenzar otro recorrido en el encuadre actual. En RViz, usa `anda_odom_visual` como marco fijo y un display **Odometry** para `/anda/camara/odom`. El display **Image** puede mostrar `/anda/camara/marcas` o `/anda/camara/mascara_piso` con fiabilidad **Best Effort**.

La altura, el ángulo y el campo visual iniciales son aproximados. La estimación usa un piso plano observado con una sola cámara. El desenfoque, una superficie lisa o un giro que saque el piso de vista pueden interrumpir el seguimiento. Hay deriva si se acumulan movimientos sin volver a observar la referencia. El visor excluye superficies muy oscuras y objetos que contrastan con el piso cercano, como ruedas y patas metálicas. Un objeto con color y luminosidad similares al piso puede pasar el filtro RGB.

Para comparar el seguimiento con contraste local sobre la imagen gris, inicia el visor con `clahe:=true`. El ajuste se aplica al seguimiento, y la detección del piso sigue usando la imagen en color. El título del visor indica cuando CLAHE está activo.

**ANDA · Puntos de referencia** muestra el mismo video con los puntos que usa el seguimiento visual. Los puntos cian están seleccionados para el seguimiento y los verdes son las coincidencias confirmadas en el último fotograma mostrado. Si cierras esa ventana, puedes volver a abrirla con **Ver puntos de referencia** desde el visor principal.

## Guías radiales

La primera pose válida fija el centro sobre el piso. La dirección horizontal sale del eje frontal óptico estimado por OpenCV. Las guías son tangentes rectas y normales a la mirada filtrada. La geometría se actualiza hasta 15 Hz y cada fotograma las reproyecta con su homografía. La máscara RGB recorta los píxeles ocluidos o sin piso confirmado. Si divide una guía, se conserva su tramo continuo de mayor área en la imagen. Cuando falta una pose métrica válida o la cámara apunta casi en vertical se ocultan las guías.

El recentrado entra a la distancia configurada y se desactiva al acercarse a la mitad de ese umbral. Al avanzar en línea recta, el centro se mueve por múltiplos de la separación para conservar la posición de las guías compartidas. El ajuste lateral es gradual. Durante el giro, la orientación sigue la mirada filtrada, por lo que las tangencias cambian de posición.

| Argumento del launch | Valor inicial |
| --- | --- |
| `geometria` | `radial`. Usa `corredor` para comparar con el algoritmo anterior. |
| `referencia_automatica` | `false` en radial y `true` en corredor. Al usar `visor:=false` con referencia manual, llama al servicio `/anda/camara/tomar_referencia` con la cámara apuntando al piso. |
| `separacion_m`, `longitud_m`, `grosor_m` | 0,64 m, 1,10 m y 0,067 m |
| `radio_maximo_m`, `max_lineas` | 4 m y 6 guías |
| `suavizado_giro_s`, `suavizado_posicion_s` | 0,18 s y 0,20 s |
| `frecuencia_geometria_hz`, `recentrado_m` | 15 Hz y 2 m |

Para desactivar el recentrado usa `recentrado_m:=0`. Si lo habilitas, el umbral debe ser al menos dos separaciones y menor que el radio máximo.
