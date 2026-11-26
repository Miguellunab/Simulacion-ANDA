# Instrucciones para agentes

## Proyecto

- Este repositorio es un espacio de trabajo de ROS 2 Jazzy. El paquete `anda_sim` vive en `src/anda_sim` y se compila con `colcon`.
- La simulación usa Python. Declara las dependencias de ROS en `package.xml` y evita dependencias innecesarias. Si se incorpora JavaScript, prefiere `pnpm` y respeta el gestor y el archivo de bloqueo del proyecto.
- `escena.py` publica la cámara sintética y su pose. `movimiento.py` calcula la marcha y las colisiones. `lineas.py` genera las marcas para ambos escenarios usando la nube etiquetada y TF.
- Documenta los cambios de uso en el README principal, los detalles técnicos del simulador en `src/anda_sim/README.md` y la integración con hardware en `docs/`.

## Verificación

Para cambios de código, compila desde la raíz en un entorno con ROS 2 Jazzy.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select anda_sim
source install/setup.bash
```

- Ejecuta las pruebas relevantes. Para comprobar cambios de ejecución, usa `ros2 launch anda_sim suelo.launch.py rviz:=false` y el dominio ROS que indique el launch.
- Comprueba en RViz los cambios visuales o de movimiento con los escenarios que afecten.
- Revisa `git status` y `git diff` antes de incluir cambios. Evita incorporar `build/`, `install/`, `log/`, paquetes locales ajenos a ANDA o credenciales.
