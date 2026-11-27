# Evaluación de ANDA · Fase 2

La referencia funcional de la fase 1 es `anda-fase-1` (`e9f42e1`). Se compiló desde un worktree independiente y pasaron sus siete pruebas originales. El modo **Ideal** de la fase 2 reproduce la entrada etiquetada con pose exacta para poder evaluar ambas entradas con el mismo renderizador, trazado y métricas. Para comparar la aplicación completa anterior, usa el worktree de la etiqueta.

## Repetir la prueba

Con ROS 2 Jazzy y el paquete compilado, inicia el simulador sin interfaz.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch anda_sim suelo.launch.py rviz:=false dominio_ros:=57
```

En otra terminal, desde la raíz del workspace, ejecuta la matriz. Usa un único launch en ese dominio y mantén Qt cerrado para que los controles no sobreescriban los ajustes.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ROS_DOMAIN_ID=57 python3 src/anda_sim/test/evaluar_fase2.py
```

Cada ensayo usa cinco segundos por defecto, semilla de sensor 42 y pose inicial del escenario indicado. La matriz reinicia la sesión antes de cada caso. Los ensayos de marcha avanzan desde 0,8 s hasta 2,8 s y después se desplazan lateralmente hasta 3,7 s. Se puede elegir una parte de la matriz con `--casos` o repetirla con otra duración mediante `--segundos`. La trayectoria y los tiempos de proceso pueden variar por la planificación del sistema.

## Definiciones

- **Precisión** divide las predicciones correctas de suelo entre todas las predicciones de suelo. **IoU** usa solo los puntos observados. **Recuperación total** incluye en el denominador los puntos de suelo de la cámara ideal perdidos por el sensor. La **cobertura** mide los puntos válidos recuperados de cualquier clase dentro de las capturas puntuadas.
- **Huella no transitable** audita muestras a lo ancho y largo de las marcas activas tras convertirlas de la pose estimada a la real. Cuenta muestras fuera del piso permitido o en la huella de objetos que invaden el paso. Mide ubicación en planta. El error vertical es una métrica propia. El auditor trabaja también con la presentación monocular cerrada y considera todas las marcas activas, incluidas las que están fuera de la abertura.
- **Error de registro** mide cuánto cambia un extremo entre la posición planeada y la aparente en el mundo real. El **salto** usa extremos con el mismo ID en mediciones consecutivas y el **desplazamiento** compara con su primera aparición. En Dinámico, un ID representa una posición ordinal en la secuencia y el salto incluye recálculos y sustituciones de filas.
- **Latencia** se mide desde la captura hasta la salida del nodo de líneas, justo antes de publicar los marcadores. Incluye el transporte simulado, la sincronización y el cálculo. El tiempo de encendido de una marca incluye también su fundido de entrada. La retirada y recuperación ante fallos usan los cambios de estado del sensor muestreados cada 100 ms.
- **Entregadas** es el conteo del sensor antes del último informe del ensayo. **Puntuadas** cuenta observaciones con predicción y referencia asociadas. La diferencia refleja capturas omitidas, vencidas o que llegan al límite de la ventana. Una celda con raya indica que faltó denominador o evidencia para calcular la métrica.

## Resultados medidos

Ejecución en el contenedor `ros-jazzy` de Fedora, con `rviz:=false`, sin Qt y con la vigencia predeterminada de 350 ms. Los porcentajes se redondean a dos decimales.

| Ensayo | Puntuadas / entregadas | Precisión (%) | IoU observada (%) | Recuperación total (%) | Máx. de marcas | Huella no transitable (%) | Latencia p95 (ms) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Casa, cámara ideal | 49 / 50 | 100,00 | 100,00 | 100,00 | 6 | 0,00 | 80,52 |
| Casa, percepción | 28 / 50 | 100,00 | 99,38 | 99,38 | 6 | 0,00 | 89,71 |
| Parque, percepción | 31 / 50 | 100,00 | 100,00 | 100,00 | 6 | 0,00 | 81,93 |
| Escalón de 6,5 cm | 48 / 50 | 99,43 | 97,87 | 98,42 | 2 | 0,00 | 98,64 |
| Escalón, ruido de 6 cm y pérdida del 60 % | 50 / 50 | 97,96 | 31,02 | 12,47 | 0 | — | 60,85 |
| Césped camuflado al 100 % | 49 / 50 | 47,36 | 47,36 | 100,00 | 6 | 54,00 | 72,36 |
| Marcha en modo anclado | 48 / 50 | 99,99 | 99,19 | 99,21 | 8 | 0,00 | 81,71 |
| Marcha en modo dinámico | 50 / 50 | 99,99 | 99,23 | 99,23 | 6 | 0,00 | 66,38 |
| Marcha con deriva y sesgos de pose | 39 / 39 | 99,99 | 99,21 | 99,23 | 7 | 0,00 | 126,17 |
| Sensores combinados, anclado | 30 / 30 | 99,99 | 98,32 | 63,91 | 0 | — | 165,53 |
| Sensores combinados, dinámico | 29 / 29 | 99,98 | 98,31 | 63,94 | 0 | — | 161,46 |
| Latencia configurada de 450 ms | 0 / 46 | — | — | — | 0 | — | — |
| Seguimiento intermitente | 38 / 40 | 100,00 | 99,37 | 99,37 | 6 | 0,00 | 77,24 |
| Pérdida del 100 % de profundidad | 50 / 50 | — | — | 0,00 | 0 | — | 40,27 |
| Mirada horizontal sin suelo visible | 50 / 50 | — | — | — | 0 | — | 30,35 |

| Ensayo | Error de posición p95 (cm) | Error angular p95 (°) | Error de registro p95 (cm) | Salto p95 (cm) | Error de altura p95 (cm) |
| --- | ---: | ---: | ---: | ---: | ---: |
| Marcha en modo anclado | 0,00 | 0,00 | 0,00 | 0,00 | 0,05 |
| Marcha en modo dinámico | 0,00 | 0,00 | 0,00 | 79,79 | 0,04 |
| Marcha con deriva y sesgos de pose | 55,91 | 5,65 | 50,90 | 9,71 | 11,15 |
| Sensores combinados, anclado | 56,27 | 5,63 | — | — | — |
| Seguimiento intermitente | 0,02 | 0,23 | 0,54 | 0,60 | 0,26 |

- Con césped camuflado y pose exacta, se clasificaron como piso 828 101 puntos de césped en las capturas puntuadas. El 54,00 % de las muestras de huella quedó en superficies no transitables.
- El escalón de 6,5 cm dejó marcas antes del bloqueo y tuvo errores cerca de los contactos entre superficies. Con ruido de 6 cm y 60 % de pérdida, la recuperación total cayó y la rejilla dejó de habilitar marcas.
- El ensayo combinado usó ruido de profundidad de 2 cm, pérdida del 35 %, 6 Hz, 120 ms de latencia, 180 ms de desfase, deriva de 12 cm/s y sesgos de 3° en inclinación y alabeo y 5° en rumbo. El suelo recuperado en la nube observada siguió siendo preciso y discontinuo. Ambos modos se quedaron sin marcas.
- Ante una interrupción configurada de 1,1 s tras 2 s activos, se observó retirada a los 217 ms desde el primer aviso muestreado del apagón. Las marcas se recuperaron 11 ms después del primer aviso muestreado de retorno. Con 450 ms de latencia se rechazaron todas las capturas antes de generar marcas.
- Se comprobó en Qt el cambio de color y de escenario. En RViz se revisaron las escenas, las marcas en 3D y el fondo monocular de la casa, el parque y el desafío. Con otro estilo se observaron marcas azules de 10 cm y se confirmó el límite de tres marcas en el tópico. En esa comprobación gráfica se usó también una vigencia de 650 ms para observar la proyección bajo carga.
- La compilación y las 13 pruebas del paquete terminaron sin fallos. Las pruebas cubren el anclaje durante avance, retroceso, giro y desplazamiento lateral, veto por obstáculos, segmentación, selección de capturas con TF pendiente, reproducibilidad de errores, separación de líneas y proyección sobre cualquier fondo.

## Alcance y límites

- El fallo con césped camuflado es un error de seguridad del enfoque actual. Las dos superficies son coplanares y el color que utilizaba el filtro deja de distinguirlas. El simulador permite observar las marcas equivocadas y la referencia mide su extensión.
- Con ruido y pérdidas combinadas, el requisito de continuidad de la rejilla es conservador. Aun con alta precisión de las clasificaciones positivas, los huecos y puntos fuera del plano pueden suprimir por completo las marcas. El caso del escalón muestra por qué precisión por punto y proyección segura se deben evaluar por separado.
- En reposo se puntuaron 28 de 50 capturas de la casa y 31 de 50 del parque. La telemetría de esos ensayos registró faltas de TF dentro del plazo y vencimientos de la observación. La precisión tabulada corresponde a las capturas que llegaron a evaluarse.
- El detector busca un plano dominante por captura con una hipótesis de altura y una vertical aproximada. Los ensayos no cubren escaleras recorribles, rampas enlazadas, multipath de profundidad, iluminación real o materiales variados. La inspección independiente de la huella usa las cajas y el pavimento sintéticos.
- La pose simulada tiene sesgos y deriva parametrizados. Quedan fuera del modelo los saltos de relocalización, las oclusiones temporales de cámaras independientes, los errores de reconstrucción estéreo correlacionados y el movimiento de obstáculos. La proyección es monocular y los tiempos corresponden a ROS en este equipo. La integración VITURE necesita calibración y mediciones de sincronización y presentación en el dispositivo.

## Archivos

| Área | Archivos |
| --- | --- |
| Percepción y corredor | [percepcion.py](../src/anda_sim/anda_sim/percepcion.py), [lineas.py](../src/anda_sim/anda_sim/lineas.py), [corredor.py](../src/anda_sim/anda_sim/corredor.py), [anclaje.py](../src/anda_sim/anda_sim/anclaje.py) |
| Sensores, pose y presentación | [sensores.py](../src/anda_sim/anda_sim/sensores.py), [escena.py](../src/anda_sim/anda_sim/escena.py), [proyeccion.py](../src/anda_sim/anda_sim/proyeccion.py), [mundos.py](../src/anda_sim/anda_sim/mundos.py), [movimiento.py](../src/anda_sim/anda_sim/movimiento.py) |
| Mensajes y evaluación | [geometria.py](../src/anda_sim/anda_sim/geometria.py), [telemetria.py](../src/anda_sim/anda_sim/telemetria.py), [evaluacion.py](../src/anda_sim/anda_sim/evaluacion.py) |
| Qt y arranque | [controles.py](../src/anda_sim/anda_sim/controles.py), [ajustes.py](../src/anda_sim/anda_sim/ajustes.py), [suelo.launch.py](../src/anda_sim/launch/suelo.launch.py), [suelo.rviz](../src/anda_sim/config/suelo.rviz), [setup.py](../src/anda_sim/setup.py), [package.xml](../src/anda_sim/package.xml) |
| Pruebas | [test_percepcion.py](../src/anda_sim/test/test_percepcion.py), [test_proyeccion.py](../src/anda_sim/test/test_proyeccion.py), [evaluar_fase2.py](../src/anda_sim/test/evaluar_fase2.py). Las pruebas existentes de [test_anclaje.py](../src/anda_sim/test/test_anclaje.py) se ejecutan con el mismo paquete. |
| Guías | [README principal](../README.md), [descripción técnica](../src/anda_sim/README.md), [integración con gafas](integracion-gafas.md) |
