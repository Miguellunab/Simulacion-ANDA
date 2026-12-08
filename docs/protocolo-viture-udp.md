# Protocolo ANDA–VITURE sobre UDP

El modo local de `anda-viture` no usa la red. En el modo opcional `anda-viture --udp`, el simulador publica el paquete a IPv4 UDP, por defecto al broadcast `255.255.255.255:45454`; el receptor escucha en todas las interfaces. Se puede fijar el destino con `viture_host` y `viture_port` en `suelo.launch.py` y el puerto de escucha con `--port`.

Todos los enteros y flotantes se codifican en orden de red. Los flotantes son IEEE-754 de 32 bits. Un datagrama contiene una cabecera seguida por cero o más registros:

| Campo | Formato | Contenido |
| --- | --- | --- |
| Cabecera | `!4sBBIHH7f` | `ANDA`, versión 1, flags, secuencia, cantidad, revisión de ancla, posición XYZ y cuaternión XYZW del TF `odom -> glasses_link`. |
| Registro | `!iB11fH` | ID, acción, extremos XYZ XYZ, ancho, color RGBA y vigencia en ms. |

La bandera 0 indica que la pose de ancla está disponible. Las acciones compatibles son `ADD` (0), `DELETE` (2) y `DELETEALL` (3). El renderizador descarta secuencias antiguas y elimina cada marca al vencer su vigencia. Los cambios de `/anda/reinicio_seguimiento` incrementan la revisión de ancla y fuerzan una alineación nueva con la pose Carina estable.

El sistema de coordenadas de entrada es ROS (`x` adelante, `y` izquierda, `z` arriba). El renderizador lo convierte al sistema OpenGL de Carina (`x` derecha, `y` arriba, `z` atrás), conserva el eje vertical y calcula una rotación de rumbo y una traslación para hacer coincidir las poses iniciales. La tecla **R** recalcula esa alineación desde la pose actual.
