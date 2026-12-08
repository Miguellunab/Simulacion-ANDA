# ANDA-VITURE

## Suelo estéreo con ROS 2

Conecta las VITURE por USB-C como única pantalla física de la Arduino UNO Q.
Abre una terminal **en el escritorio del UNO Q** para que la ventana pueda
usar la sesión gráfica. Si ya hay un visor abierto, ciérralo con
`bash control.sh salir` antes de iniciar otro.

Si ya tienes el proyecto en la placa, abre el visor y la ventana de cámaras así:

```bash
cd /home/arduino/ANDA-VITURE
/usr/bin/python3 -B anda_ros_app.py --desktop --eye-height 1.10
```

Usa tu altura ocular medida en metros. **1,10 m** fue el valor provisional de
la última prueba. Para arrancar solo el visor de las gafas desde SSH, omite
`--desktop`.

La ventana muestra ambos fotogramas y el resultado de la detección.
Verde indica puntos de suelo,
rojo indica puntos elevados (posibles obstáculos) y azul indica puntos con
profundidad que el sistema no clasificó. El texto bajo las imágenes muestra
si falta una pose sincronizada, un plano o puntos suficientes para dibujar.
La ventana usa Tk y Pillow y consume las capturas del mismo proceso que
proyecta en las gafas. Cerrarla deja activo el visor.

Usa como altura ocular la distancia en metros entre el suelo y tus ojos.
Conecta el teléfono con **ANDA**, selecciona el género y habilita la música.
Al inclinarte por debajo de −20°, el visor muestra marcas donde el estéreo
confirma el suelo y el reproductor inicia la pista. Al levantar la cabeza
por encima de −17°, se ocultan las marcas y se pausa la pista.

Desde una segunda terminal, entra a la misma carpeta y envía órdenes por ROS 2:

| Comando | Efecto |
| --- | --- |
| `bash control.sh estado` | Lee la inclinación, pares estéreo, puntos de suelo, marcas y estado de audio. |
| `bash control.sh calibrar` | Descarta el plano seguido y lo vuelve a estimar con imágenes nuevas. |
| `bash control.sh altura 1.70` | Cambia la altura ocular y vuelve a estimar el plano. |
| `bash control.sh ver_camaras` | Muestra ambas cámaras lado a lado en las VITURE. |
| `bash control.sh ocultar_camaras` | Vuelve a la vista del suelo. |
| `bash control.sh salir` | Cierra el visor y su nodo ROS 2. |

El visor empareja cada captura izquierda/derecha con la pose Carina a su
marca de tiempo, triangula puntos y estima el plano de suelo. Dibuja marcas
en coordenadas del mundo con la pose 6DoF actual, y retira las marcas si
caduca la captura o si el suelo deja de confirmarse. Si hay puntos suficientes
para una marca corta, puede mostrarla aunque falten datos para el corredor
completo. La vista de cámaras
permite revisar encuadre y textura. **Calibrar** reestima el plano. Los
parámetros ópticos de `estereo/calibration/` son iniciales y necesitan
validarse con esta unidad antes de confiar en distancias absolutas.

Si se pierde la pose 6DoF continua, una captura reciente con pose
sincronizada permite mostrar una referencia local. El visor indica
`Pose de la captura` mientras usa ese modo. Si las referencias aparecen
solo a ciertas alturas, mide desde tus ojos hasta el suelo en la postura
de uso y actualiza el valor con `bash control.sh altura 1.65`.

La UNO Q ejecuta el visor y BLE en Debian. La imagen local
`ros:jazzy-ros-base` aloja el nodo y la CLI y se conecta al visor por un
socket Unix. Publica `/anda/estado` y `/anda/inclinacion`. La cámara y el
renderizado se procesan localmente en el visor.

## Descargar y compilar desde GitHub

```bash
git clone --branch feature/anda-viture-diagnostico-estereo --single-branch \
  https://github.com/Miguellunab/Simulacion-ANDA.git Simulacion-ANDA-diagnostico
cd Simulacion-ANDA-diagnostico/ANDA-VITURE
```

La aplicación usa el SDK de VITURE para Linux ARM64 con su fuente Raylib
en `unoq-compat`, la imagen Docker `ros:jazzy-ros-base` y las dependencias
de Python del sistema (D-Bus, GLib, Pygame, Tk y Pillow con ImageTk).
El usuario debe tener acceso a las gafas por USB, a DRM y a Docker.
Si falta la imagen de ROS 2, puedes obtenerla con
`docker pull ros:jazzy-ros-base`.

En esta placa, compila con el Raylib DRM que ya está disponible:

```bash
cmake -S estereo -B build/estereo \
  -DVITURE_SDK_ROOT=/home/arduino/VITURE_XR_Glasses_SDK_for_Linux_arm64 \
  -DRAYLIB_DRM_ARCHIVE=/home/arduino/anda_ros2/Simulacion-ANDA-viture/build/viture-display/raylib/raylib/libraylib.a
cmake --build build/estereo -j2
```

En otra placa, puedes omitir `-DRAYLIB_DRM_ARCHIVE` para compilar Raylib
desde la fuente del SDK con los encabezados de DRM, GBM, EGL y GLES.
Una vez compilado, ejecuta `/usr/bin/python3 -B anda_ros_app.py --desktop --eye-height 1.10`
desde la carpeta que acabas de clonar.

## Prueba anterior de inclinación y Bluetooth

Prueba de integración para Arduino UNO Q y VITURE Luma Ultra. El teléfono
elige la canción por BLE y el sensor Carina de las gafas mide la inclinación
por USB-C. El visor conserva la indicación del último comando recibido.

Conecta las gafas como única pantalla y ejecuta desde una terminal de la placa
con acceso al dispositivo DRM y al Bluetooth del sistema:

```bash
cd /home/arduino/ANDA-VITURE
/usr/bin/python3 visor_ble.py
```

En la app ANDA, conecta con **ANDA** y elige un género. Usa Siguiente o
Anterior para elegir la pista y Velocidad para elegir la versión por BPM.
Al mirar hacia abajo hasta **−20°**, aparece una línea y arranca el audio.
Al subir por encima de **−17°**, la línea se oculta y el audio se pausa.
Pausar en la app deshabilita la música y Reproducir vuelve a habilitarla.
Si pruebas con un cliente GATT
genérico, busca el servicio `6e400001-b5a3-f393-e0a9-e50e24dcca9e` y escribe
los bytes en la característica `6e400002-b5a3-f393-e0a9-e50e24dcca9e`.

Usa **Ctrl+C** en la terminal para cerrar el visor y retirar el anuncio BLE.
Con `--demo` puedes comprobar la imagen con comandos e inclinación simulados.
`/usr/bin/python3 carina.py` comprueba la lectura USB de la inclinación.
La prueba usa el SDK local de VITURE en modo 3DoF, Pygame con DRM/KMS y
BlueZ a través de `python3-dbus` y `python3-gi`. La música sale por el
dispositivo predeterminado de Linux. Si `pactl list short sinks` muestra
solo `auto_null`, el sistema tiene una salida virtual y no se oirá la pista.
