# ANDA · Geometría radial

## Diagnóstico previo

| Ruta | Pose y plano | Marcas y renderizado |
| --- | --- | --- |
| Simulación | `anda_escena` integra `/anda/movimiento` con colisiones. TF publica `odom → glasses_link → glasses_optical` y `odom → anda_rumbo`. El piso es `z = 0` en `odom`. | `anda_lineas` sincroniza `/anda/sensor/nube` con TF y publica `/anda/lineas`. RViz muestra marcas y escena. `anda_escena` renderiza `/anda/sim/gafas/image_raw` con una apertura distinta a la cámara de sensado `/anda/sim/camara/image_raw`. |
| Cámara USB | `captura_rgb` publica `/anda/camara/image_raw`. `anda_camara` sigue el piso con flujo óptico, RANSAC y ORB. PnP estima pose métrica a partir de la altura, la inclinación y el campo visual iniciales. Publica `/anda/camara/odom` y TF `anda_odom_visual → anda_camara_visual_optica`. | Publica `/anda/camara/marcas` y `/anda/camara/mascara_piso`. El mapa actual ancla contornos al piso y recorta oclusiones observadas en RGB. |
| Banco radial | Los controles generan una posición métrica y una dirección frontal simuladas. El visor fija el centro radial al iniciar. | El núcleo entrega segmentos al plano cenital de Qt. El banco se instala como ejecutable del paquete ROS y funciona sin publicar tópicos ni TF. |

El proyecto no tiene equivalentes explícitos a `map`, `base_link` o `ground`. Cada ruta representa el suelo en su propio marco de odometría. La cámara USB usa una aproximación monocular de piso plano. En el repositorio no se encontró seguimiento ArUco operativo, un mapa métrico de obstáculos de la cámara real ni un proveedor 6DoF de VITURE conectado.

## Fase 1 · Cálculo y vista cenital

La primera pose fija `C = (x₀, y₀, 0)`. El núcleo proyecta y normaliza la mirada para obtener `V`, calcula `Pₙ = C + n·d·V` y genera el segmento `Pₙ ± (L/2)·(−Vᵧ, Vₓ, 0)`. Ambos extremos tienen `z = 0`. Los índices de circunferencia actúan como identificadores. La separación de líneas es un múltiplo entero de la separación radial para conservar la tangencia exacta.

Con mirada constante, la traslación no mueve las líneas. Al rebasar una referencia se retira de inmediato y al volver a verla por delante recupera su índice. El giro rota las tangentes alrededor del centro fijo. La perpendicularidad se cumple en cada actualización y las tangentes pueden cambiar de posición durante el giro. El suavizado y el recentrado con histéresis pertenecen a la Fase 3. La pérdida simulada de pose o una mirada casi vertical ocultan las guías de inmediato.

`radial.py` calcula la geometría sin ROS ni Qt. Solo el modo de malla calcula puntos discretos y los conserva mientras la ventana está abierta. La densidad se controla con la distancia objetivo por arco. El visor usa Qt ya instalado con el proyecto y responde a cambios de control sin sondear la pose en un bucle.

### Ejecutar y comprobar

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select anda_sim
source install/setup.bash
ros2 run anda_sim radial_demo --modo malla
python3 -m pytest -q src/anda_sim/test
```

En el contenedor de la Raspberry Pi, con el repositorio montado en `/project`, se puede compilar desde `/tmp/anda-workspace` con `colcon build --paths /project/src/anda_sim --symlink-install`. Carga `install/setup.sh` si el contenedor genera ese script.

1. En **Depuración de malla**, gira 15°, 45°, 90° y 180°. Los puntos amarillos deben coincidir con las tangencias y el centro.
2. Restablece la pose y mueve X e Y. Al cruzar una guía, esta debe salir de la vista. Al retroceder, debe reaparecer con la misma posición. Cambia también altura e inclinación.
3. Ajusta la inclinación a 90° o desactiva **Pose disponible**. Las guías deben desaparecer y volver cuando se recupere la pose válida.
4. Cambia a **Depuración de líneas** para ver cámara, mirada y guías. En **Visualización final**, el plano muestra solo las guías.

| Opción | Valor inicial |
| --- | --- |
| `--separacion-radial`, `--separacion-lineas` | 0,64 m cada una |
| `--separacion-puntos`, `--radio-maximo` | 0,24 m por arco, 4 m |
| `--max-referencias`, `--max-lineas` | 16 circunferencias, 6 guías |
| `--longitud`, `--grosor`, `--color` | 1,10 m, 0,067 m, `#ea2831` |
| `--minimo-horizontal` | 0,05 como fracción de la norma de la mirada 3D |
| `--modo` | `final`, con opciones `lineas` y `malla` |

### Mediciones en Raspberry Pi 4

Con los valores iniciales se generaron 6 referencias y 355 muestras de depuración. El cálculo sin Qt tardó 26,61 µs por pose, mediana de 5 series de 20 000 poses con traslación y giro. Una prueba de 240 cambios de giro por modo con Qt fuera de pantalla midió 5,14 ms por actualización en la vista final (4,75 ms de CPU) y 7,58 ms en depuración de malla (7,12 ms de CPU). El pico de memoria residente del proceso Qt durante ambos modos fue de 54,6 MiB.

Las pruebas geométricas usan una tolerancia absoluta de `1e-12` en metros para la posición y en el producto escalar entre la mirada unitaria y el segmento. Se comprobó la aparición de guías al retroceder, la recuperación después de una pose inválida y el cambio de vista. También se inició el simulador existente sin RViz en un dominio aislado. Las cifras corresponden al banco, cuyo flujo de entrada son controles simulados. La comparación del flujo completo, incluida la pérdida de fotogramas, se reserva para la Fase 5.

## Siguiente integración

El nodo USB ya usa en modo radial una adaptación de este núcleo. Accede con `ros2 launch anda_sim camara.launch.py`. La integración reutiliza la homografía, la pose y la máscara del piso del propio video. [Parámetros y arranque de la cámara](camara-usb.md)

| Fase | Trabajo y verificación |
| --- | --- |
| 2 · Entorno | Conectar la geometría al simulador de forma optativa. Clasificar suelo a partir de la nube etiquetada en libre, ocupado y desconocido. Aplicar margen y validar o recortar toda la huella de la guía. Recortar los segmentos con la óptica de la cámara o la apertura de las gafas según el renderizador. Añadir estos datos a las vistas de depuración. |
| 3 · Transiciones | Conservar identificadores e introducir filtrado angular y de posición, histéresis de recentrado y caducidad de pose. Usar una sola mirada filtrada para derivar las tangentes. Evaluar el desplazamiento en el mundo durante giros y cambios de centro. |
| 4 · Cámara real | Adaptar `anda_odom_visual` y el eje Z óptico mediante TF2, calibrar las intrínsecas y validar con la Logitech C920. Usar oclusiones RGB como evidencia de la imagen y regiones previamente definidas en el plano métrico. Mantener desconocidas las zonas sin evidencia de transitabilidad. |
| 5 · Raspberry Pi | Medir el flujo completo con depuración apagada. Comparar configuraciones con la misma entrada y registrar CPU, memoria, latencia, fotogramas perdidos y estabilidad. |
| 6 · VITURE | Sustituir el adaptador de pose cuando el SDK exponga un 6DoF calibrado y un marco de suelo. El generador seguirá recibiendo posición y mirada en metros. Mantener la pantalla y su apertura en el adaptador de renderizado. |

El banco cenital cubre la geometría y los controles simulados. La cámara USB aplica la proyección y el recorte RGB con sus propias limitaciones de seguimiento monocular. ANDA es un prototipo experimental de investigación, sin validación clínica para asistencia a la marcha o navegación autónoma.
