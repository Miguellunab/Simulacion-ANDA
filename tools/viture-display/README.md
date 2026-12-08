# Percepción ANDA en VITURE

`anda-viture` ejecuta en el UNO Q el renderizador y la primera ruta de percepción física. Lee el par mono `left0/right0` de Carina, hace matching estéreo disperso, sincroniza cada par con la pose 6DoF del timestamp de captura y transforma los puntos a coordenadas del mundo. La orientación Carina mantiene el eje vertical en gravedad; la traslación conserva la posición de las marcas cuando se mueve la cabeza.

## Tubería

1. La cámara entrega el par estéreo y sus dimensiones.
2. `StereoMatcher` compensa distorsión y prueba profundidades para las correspondencias entre cámaras. Devuelve puntos con confianza y solo usa pares de captura recientes.
3. Se estima un plano local `y = ax + bz + c` con RANSAC. El eje vertical viene de la orientación Carina, y `--eye-height` restringe dónde buscar el piso.
4. Los puntos cercanos al plano confirman suelo; puntos elevados bloquean celdas. `trace_ground_corridor` usa celdas de 16 cm, sigue tramos contiguos y propone marcas de 6,7 cm cada 64 cm.
5. Las marcas se dibujan en el mundo Carina y desaparecen si una captura nueva no confirma el corredor.

La pose Carina ya combina VIO visual e IMU; la aplicación usa esa pose fusionada. No integra a mano la aceleración bruta, que acumularía deriva sin una etapa de estimación adicional.

## Calibración

`calibration/luma-ultra-640x480.json` contiene intrínsecos, distorsión, relación estéreo y la transformación cámara-cabeza de un perfil público para Luma Ultra. El perfil no se midió en esta unidad y conserva `verified_for_this_device: false`; el programa avisa al arrancar y la interfaz lo indica. Antes de confiar en centímetros de profundidad, hay que validar el perfil contra una pared/patrón a varias distancias y revisar el signo de la profundidad. Se puede pasar otro JSON compatible con `--calibration`.

Altura ocular predeterminada: 1,65 m. Pásala al iniciar con `--eye-height 1.72` o cámbiala en caliente escribiendo `altura 1.72` en la terminal SSH y pulsando Enter. `calibrar` (también `r`) descarta el plano seguido y vuelve a estimarlo; `ayuda` lista los comandos. El formato es JSON plano con los campos `width`, `height`, `k1`, `d1`, `k2`, `d2`, `r`, `t`, `camera_to_head` y `verified_for_this_device`.

La cámara estéreo es monocroma. Esta versión distingue plano caminable y elevaciones, pero no conoce la clase semántica de césped, baldosa o materiales. Tampoco estima oclusión de las marcas en el visor.

## Diagnóstico en las gafas

- `Carina sin acceso USB`: instalar la regla udev para VID:PID `35ca:1104`, reconectar las gafas y volver a iniciar.
- `Pose Carina sin sincronía...`: la captura no encontró una muestra de pose con timestamp suficientemente cercano.
- `No se pudo confirmar el suelo`: ajustar `--eye-height`, revisar si el suelo está dentro del campo de las cámaras y validar la transformación de calibración.
- `Suelo detectado; no hay corredor...`: la nube actual no demuestra un tramo libre continuo de al menos 1,28 m; un obstáculo real también puede producir este resultado.
- La línea `Estéreo ... | suelo ... | obstáculos ... | marcas ...` reporta puntos usados por la geometría y el número de segmentos actuales.

Reconstrucción y arranque: consulta la sección [Percepción estéreo en VITURE](../../README.md#percepción-estéreo-en-viture-prototipo).
