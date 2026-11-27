# Evaluación de ANDA · Fase 2B

La comparación usa la etiqueta `anda-fase-2` (`e4aebb8`) y la rama `codex/anda-fase-2`. Se probaron ambas versiones de forma secuencial en el contenedor `ros-jazzy` de Fedora, con RViz y Qt cerrados durante la medición. Cada caso duró cinco segundos, con semilla 42 y una vigencia de 350 ms desde la captura. Los recorridos usan los mismos mandos temporizados. El tiempo de ejecución y el desplazamiento alcanzado pueden variar con la planificación de ROS y del sistema.

## Repetir la comparación

Compila cada versión en su propio worktree y abre una terminal con su entorno ROS. Para obtener el worktree de la fase 2 anterior, ejecuta `git worktree add --detach ../anda-fase-2-base anda-fase-2` desde la raíz. Inicia el launch en cada versión por separado.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select anda_sim
source install/setup.bash
ros2 launch anda_sim suelo.launch.py rviz:=false dominio_ros:=55
```

En otra terminal, carga el `install/setup.bash` de la versión que se está ejecutando. Usa siempre el archivo de prueba de la fase 2B. Desde su raíz se puede ejecutar así.

```bash
ROS_DOMAIN_ID=55 python3 src/anda_sim/test/evaluar_fase2.py --comparables
```

Omite `--comparables` en la fase 2B para añadir los escenarios nuevos. Usa `--casos` para repetir una selección. El emisor de mandos cambia los parámetros ROS cada vez que empieza un ensayo. La sesión debe tener Qt cerrado para que el panel no los sobrescriba.

## Criterios

- **Continuidad** es la proporción de muestras del auditor, a 10 Hz, en las que había alguna marca visible tras los primeros 750 ms. El porcentaje registra desapariciones a lo largo del ensayo.
- **Precisión** y **recuperación total** se calculan sobre el cruce por sello y píxel con las etiquetas de referencia. La recuperación total cuenta también el suelo de referencia que el sensor perdió. El número de capturas puntuadas contextualiza ambas métricas.
- **Huella no transitable** mide las muestras de marcas emitidas que terminan sobre terreno excluido u obstáculos, después de transformar las marcas a la pose real. La oclusión visual de RViz y de la vista monocular queda fuera de esta auditoría. La raya indica que faltan muestras para calcular un porcentaje.
- **Salto p95** mide el desplazamiento de los extremos de un mismo ID entre mediciones consecutivas. En Dinámico, la fase 2 usaba el orden de publicación como ID y la fase 2B usa la fila de separación relativa a la cámara. La comparación dinámica incluye ese cambio de identidad y el movimiento natural del modo.
- **Latencia p95** se mide desde la adquisición hasta que el nodo de líneas prepara su salida. Rechazar una captura vencida puede dejar una fila de latencia sin datos. El tiempo de cálculo se registra aparte. La retirada ante una pérdida señalada se mide desde el sello del evento cuando está disponible.

## Resultados

### Condiciones equivalentes

Cada flecha muestra fase 2 → fase 2B. El fallo combinado usa 2 cm de ruido de profundidad, 35 % de pérdida, 6 Hz, 120 ms de latencia, 180 ms de desfase, 12 cm/s de deriva, y sesgos de orientación de 3°, 5° y 3°.

| Ensayo | Continuidad (%) | Precisión (%) | Recuperación total (%) | Huella no transitable (%) | Latencia p95 (ms) |
| --- | ---: | ---: | ---: | ---: | ---: |
| Casa, cámara ideal | 69,77 → 100,00 | 100,00 → 100,00 | 100,00 → 100,00 | 0,000 → 0,000 | 56,00 → 66,05 |
| Casa, percepción | 100,00 → 74,42 | 100,00 → 99,87 | 99,37 → 99,61 | 0,000 → 0,000 | 67,92 → 79,36 |
| Parque, percepción | 100,00 → 100,00 | 100,00 → 100,00 | 100,00 → 99,99 | 0,000 → 0,000 | 73,97 → 74,82 |
| Escalón de 6,5 cm | 100,00 → 100,00 | 99,44 → 99,37 | 98,42 → 99,27 | 0,000 → 0,000 | 78,74 → 85,98 |
| Escalón con ruido de 6 cm y pérdida del 60 % | 0,00 → 0,00 | 96,67 → 98,39 | 10,97 → 27,59 | — → — | 59,92 → 82,83 |
| Césped camuflado | 95,35 → 100,00 | 47,36 → 47,34 | 100,00 → 99,99 | 53,985 → 56,431 | 71,98 → 78,69 |
| Marcha anclada | 90,48 → 100,00 | 99,98 → 99,67 | 99,16 → 95,40 | 0,000 → 0,000 | 93,33 → 102,07 |
| Marcha dinámica | 100,00 → 100,00 | 99,98 → 99,65 | 99,24 → 94,65 | 0,000 → 0,000 | 75,37 → 80,74 |
| Marcha con deriva | 100,00 → 100,00 | 99,98 → 99,86 | 99,26 → 97,75 | 0,000 → 0,000 | 121,70 → 150,15 |
| Fallo combinado, anclado | 0,00 → 60,47 | 99,98 → 99,91 | 63,91 → 58,17 | — → 0,000 | 175,16 → 194,18 |
| Fallo combinado, dinámico | 0,00 → 71,43 | 99,99 → 99,91 | 63,97 → 57,88 | — → 0,048 | 169,66 → 198,76 |
| Latencia de 450 ms | 0,00 → 0,00 | — → — | — → — | — → — | — → — |
| Seguimiento intermitente | 79,07 → 72,09 | 100,00 → 99,89 | 99,37 → 99,60 | 0,000 → 0,000 | 70,83 → 87,59 |
| Pérdida del 100 % de profundidad | 0,00 → 0,00 | — → — | 0,00 → 0,00 | — → — | 35,86 → 36,27 |
| Mirada sin suelo visible | 0,00 → 0,00 | — → — | — → — | — → — | 15,92 → 26,16 |

- En el escalón limpio se pasó de dos a seis marcas como máximo y ambas versiones mantuvieron la huella auditada dentro del piso permitido. Con ruido severo mejoró la recuperación de puntos, mientras que la continuidad del corredor siguió siendo insuficiente para habilitar marcas.
- Con error combinado, el modo anclado recuperó continuidad con cero muestras de huella bloqueada en esta pasada. En el dinámico se midió un 0,048 % de huella fuera del piso permitido. La posición real de la proyección sigue dependiendo de la calidad de la pose.
- En marcha sin degradación el salto p95 del anclaje fue de 0 cm en ambas versiones. Con deriva bajó de 10,36 a 8,18 cm. En Dinámico durante la marcha, el salto p95 pasó de 207,02 a 288,76 cm con el cambio de criterio de identidad descrito arriba.
- En marcha anclada se puntuaron 35 de 50 capturas en fase 2 y 48 de 50 en fase 2B. Los descartes de pose en ese caso bajaron de 8 a 0. En casa en reposo se puntuaron 48 de 50 en fase 2 y 37 de 50 en fase 2B, con 11 descartes de pose en la última. La sincronización sigue expuesta a retrasos de entrega y procesamiento.
- Durante el apagón, la retirada medida pasó de 204 a 15 ms y el regreso de 21 a 98 ms. La fase 2 tomaba como origen la primera muestra a 10 Hz que indicaba el cambio. La fase 2B registra el evento de seguimiento al procesarlo. Las latencias completas y el alcance de ambas mediciones están sujetos al estado de ejecución.
- La comparación muestra un coste extra de procesamiento. En casa el cálculo p95 pasó de 32,35 a 39,60 ms. Con el fallo combinado en Anclado pasó de 21,00 a 43,27 ms. La validación temporal permite volver a ajustar el plano anterior con evidencia de la captura y ejecutar RANSAC completo cuando esa evidencia baja.

### Escenarios nuevos y mitigación del camuflaje

| Ensayo | Puntuadas / entregadas | Continuidad (%) | Precisión (%) | Huella no transitable (%) | Muestras de huella en desnivel |
| --- | ---: | ---: | ---: | ---: | ---: |
| Laboratorio en reposo | 49 / 50 | 100,00 | 99,76 | 0,00 | 24444 |
| Marcha hacia la puerta y rampa | 49 / 50 | 47,62 | 99,92 | 0,00 | 21372 |
| Marcha con mirada lateral de 28° | 47 / 50 | 53,49 | 99,97 | 0,00 | 27720 |
| Laboratorio con ruido de 2 cm y pérdida del 35 % | 50 / 50 | 100,00 | 99,67 | 0,00 | 0 |
| Laboratorio, cámara ideal | 47 / 50 | 100,00 | 100,00 | 0,00 | 0 |
| Parque con requisito de césped | 50 / 50 | 100,00 | 99,99 | 0,00 | 0 |
| Camuflaje con requisito de césped | 50 / 50 | 0,00 | — | — | 0 |

- La rampa del laboratorio sube 22 cm a lo largo de 2 m. El detector ajustó una rampa y su descanso en las pruebas limpias. Con ruido y pérdida moderados sostuvo marcas en piso plano y no confirmó el tramo elevado.
- El laboratorio combina una puerta de 86 cm, una mesa del color del piso, un obstáculo de 7,2 cm y una rampa con descanso. En la prueba con mirada lateral, el desplazamiento estimado fue la fuente de rumbo en 37 capturas y no hubo huella sobre obstáculos en las marcas emitidas. La cobertura siguió siendo intermitente durante la marcha.
- El modo general confundió parte del césped camuflado con piso. Activar el requisito de evidencia visual produjo abstención con camuflaje completo y mantuvo la continuidad del parque con contraste normal.
- Pasaron 23 pruebas automatizadas en ROS 2 Jazzy. Las nuevas incluyen un obstáculo de 7 cm entre retornos aislados, puerta estrecha, hueco desconocido, rampa y descanso, mesa y plataforma aislada, giro con huecos, fundidos, asociación de pose, control de rumbo y oclusión por profundidad.
- Se verificó desde Qt que el ajuste de marcha independiente, la fuente estimada y el selector de oclusión llegaban a ROS. En la comprobación se avanzó 0,53 m en X con la cabeza orientada a 28,4° y sin desplazamiento lateral apreciable. En RViz se inspeccionaron la escena 3D y la vista de las gafas en casa, parque y laboratorio, con marcas visibles también sobre la subida y el descanso. Al cerrar ese ensayo gráfico con Ctrl+C, RViz emitió `std::system_error: Invalid argument`. Los tres nodos de ANDA salieron limpiamente.

## Alcance

- El modelo presupone una altura de cámara calibrada y una vertical aproximada. Con los ajustes iniciales, un tablero dominante a 43 cm de altura quedó indeterminado. Un desnivel cuya cota siga dentro de la banda de altura puede ser ambiguo si su unión con el piso queda fuera del campo de visión.
- La extensión geométrica cubre una rampa ascendente y un descanso horizontal observado desde ella. El comportamiento ante descensos, rampas encadenadas o superficies sin conexión visible requiere ensayos adicionales. La puerta se valida por la continuidad del suelo visible y las celdas disponibles.
- La rejilla detecta obstáculos pequeños cuando hay retornos coherentes. Un único punto ambiguo se queda sin clasificar. La falta de evidencia puede interrumpir las marcas, y la resolución de 16 cm y el campo de visión limitan los pasos que se pueden demostrar transitables.
- Un movimiento lento, la deriva y la oscilación pueden volver ambiguo el rumbo estimado. Cuando la marcha y la mirada se separan, se sigue necesitando que la cámara observe suelo alrededor del recorrido inferido. El algoritmo conserva su dependencia de la calidad de la pose.
- El modo conservador de césped exige evidencia visual coplanar. Sirve para abstenerse en el caso de camuflaje completo. Las superficies coplanares de apariencia idéntica siguen siendo ambiguas en el modo general y el color por sí solo tiene un alcance limitado.
