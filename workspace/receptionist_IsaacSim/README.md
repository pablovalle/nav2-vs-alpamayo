# Recepción con Unitree G1 y Go2 en Isaac Sim

## Elegir escenario y robot

Desde la raíz del repositorio, combina `--scenario university|hall` y `--robot g1|go2`.

```bash
bash receptionist_IsaacSim/run_demo.sh --scenario university --robot g1 --nav
bash receptionist_IsaacSim/run_demo.sh --scenario hall --robot go2 --nav
```

Nav2 y el asistente están disponibles con `--nav` en ambos escenarios y son el modo predeterminado. En Hall, elige `--keyboard` para usar los controles clásicos. Consulta los controles, el recorrido grabado del Go2 y el flujo de actualización en la [guía de Hall MU](hall_mu/README.md).

Añade `--game-controls` a cualquiera de los dos escenarios para conducir con las flechas, acelerar con **Espacio** y usar la cámara que gira con el robot. [Comandos del modo manual de University](../docs/launch_simulators.md#university-con-las-flechas)

## Lanzar la demo en directo

Necesitas una estación Linux x86_64 con NVIDIA RTX y el repositorio completo (los paquetes ROS se compilan desde `../src/`). Desde dentro de esta carpeta, ejecuta:

```bash
bash run_demo.sh --robot g1
bash run_demo.sh --robot go2
```

El lanzador abre Isaac Sim con la cámara detrás del robot seleccionado y arranca Nav2 y el asistente. Espera a que aparezca la consola de texto en **esa misma terminal** y escribe:

```text
Robot llévame al baño
```

El robot sale de la zona de descanso. Al acercarse a secretaría activa el cruce del peatón. La cámara sigue el recorrido del robot. Pulsa Ctrl+C en la terminal para cerrar la demo.

El G1 es el robot predeterminado. Go2 usa la política Walk de `go2-paola`. El primer arranque descarga y verifica el modelo USD de NVIDIA. Usa el perfil [go2.yaml](policy/go2.yaml), su propia [configuración de Nav2](policy/nav2_go2.yaml) y un escáner 2D a la altura del chasis. El lanzamiento directo de ROS 2 acepta `robot:=go2`. [Ejemplo oficial de NVIDIA](https://docs.isaacsim.omniverse.nvidia.com/latest/robot_simulation/ext_isaacsim_robot_policy_example.html)

## Grabación y rendimiento

La demo guarda automáticamente la cámara del simulador en `runs/live-demo-*/isaacsim.mp4`, a 20 fotogramas por segundo de simulación. Al pulsar Ctrl+C o Ctrl+D se finaliza el archivo y la terminal muestra su ruta. El vídeo contiene la imagen de la escena, sin audio ni paneles del editor. FFmpeg debe estar disponible en el equipo.

El modo normal usa 1920 × 1080 nativos y DLAA. Para obtener la mayor calidad, ejecuta `bash run_demo.sh --quality` (también disponible como `--path-traced`). El visor y el MP4 se renderizan a 3840 × 2160 con trazado de caminos, 32 muestras por píxel y hasta 8 rebotes de iluminación. El MP4 usa menos compresión y ocupa más espacio. El visor sigue mostrando el recorrido en directo y la simulación puede avanzar más despacio mientras calcula cada imagen.

Si el equipo responde despacio, puedes mantener la grabación y reducir la resolución del visor a 960 × 540.

```bash
bash run_demo.sh --light
```

Usa `--no-video` si quieres ejecutar la demo sin grabar.

## Instalación

El instalador prepara dos entornos Conda: `receptionist-isaacsim` para Isaac Sim 4.5 y Python 3.10, y `receptionist-isaacsim-ros` para ROS 2 Humble, Nav2 y PyTorch. El lanzador activa los entornos, compila los paquetes ROS del repositorio (`../src/`) y descarga el avatar verificado al primer arranque. La escena OpenUSD, las texturas, el mapa y la política de marcha se incluyen en esta carpeta. [Instalación oficial de Isaac Sim 4.5](https://isaac-sim.github.io/IsaacLab/v2.0.1/source/setup/installation/pip_installation.html)

```bash
bash setup.sh
bash run_demo.sh
```

Las descargas de la primera instalación ocupan varios GB. El lanzador pregunta por la licencia de NVIDIA antes de iniciar el motor. En macOS puedes utilizar el escritorio remoto de una estación Linux con RTX. El lanzador nativo de esta carpeta requiere Linux.

## Escena, materiales y comportamiento

| Qué quieres cambiar | Archivo |
| --- | --- |
| Geometría, mobiliario, acabados y luminarias | [scene/reception.usdc](scene/reception.usdc) y [scene/textures](scene/textures/). Abre el USD en Isaac Sim para editarlo. |
| Mapa de Nav2, destinos y máscara de exclusión | [../src/rcpt_bringup/maps](../src/rcpt_bringup/maps/) |
| Apariencia y animación del visitante | [actors.py](actors.py) |
| Punto de activación, tiempos, recorrido y destino | [Escenario de cruce](suites/mainfloor-pedestrian-crossing.json) |
| Integración PhysX, render y cámara del visor | [engine.py](engine.py) y [camera.py](camera.py) |
| Rayos y contactos del escenario | [sensors.py](sensors.py) |
| Conexión con el controlador de marcha y ROS | [ros_simulator.py](ros_simulator.py) |

Después de editar archivos de un paquete ROS, usa `bash run_demo.sh --rebuild`. Cada ejecución interactiva guarda en `runs/live-demo-*/` la escena `reception.usdc`, sus texturas y los registros `launch.log` e `isaac.log`. Puedes abrir el USD en Isaac Sim y elegir las cámaras de la zona de descanso, las máquinas y secretaría bajo `/World/Cameras`. Para mover el USD a otro equipo, copia también la carpeta `textures` contigua.

PhysX integra el G1 de base flotante con las inercias, límites y 12 articulaciones del modelo de Unitree. La política calcula objetivos a 50 Hz y el controlador aplica pares a 500 Hz. La política, la odometría y la cámara toman la pose directamente de PhysX. Las comprobaciones de oclusión de la cámara también usan consultas de PhysX. Los barridos y la nube de profundidad conservan el muestreo del proyecto y consultan las colisiones de PhysX. El peatón es un actor cinemático con la malla texturizada y las animaciones Idle y Walk de Rocketbox.

El mobiliario conserva las cinco mesas altas con cuatro banquetas cada una, las tres mesas bajas entre tres pares de sofás y las tres máquinas de aperitivos junto a la de café. Las colisiones de arquitectura y actores usan las formas de colisión OpenUSD. El mobiliario decorativo conserva su función visual.

## Validar un recorrido

```bash
bash run_demo.sh --validate
```

La validación ejecuta la orden del escenario automáticamente en una simulación sin ventana. Guarda la trayectoria, los contactos, las personas que completaron el cruce y el resultado de la navegación en `runs/`. Puedes añadir una suite JSON de la planta principal después de `--validate`. Los identificadores `g1_mainfloor` y `g1_mainfloor_realistic` usan la escena OpenUSD incluida.

Para documentar un experimento conserva la suite, `run.json`, `results.csv`, la escena con sus texturas, la revisión Git y las versiones del driver y del simulador. El plano procede del levantamiento SLAM. Las alturas y las luminarias son aproximaciones visuales. Los sensores usan rayos geométricos y odometría de referencia. Una comparación fotométrica con el edificio o una evaluación de transferencia al robot físico requiere mediciones del lugar.

## Procedencia visual

Las texturas base y los paneles de la escena se documentan en la [procedencia del proyecto](scene/PROVENANCE.md). Los mapas de normales OpenGL y rugosidad de 1K de esta carpeta son CC0. Para terrazo, madera, yeso, hormigón, tierra y corteza se usaron los canales `nor_gl` y `Rough` de los mismos escaneos de Poly Haven. La tapicería utiliza `NormalGL` y `Roughness` de Fabric 082 A. El visor aplica los mapas de color en sRGB y los canales de datos en espacio lineal. [Licencia de Poly Haven](https://polyhaven.com/license) · [Fabric 082 A de ambientCG](https://ambientcg.com/view?id=Fabric082A) · [Licencia del avatar](rcpt_isaacsim/ROCKETBOX_LICENSE.txt)

El modelo G1 y la política se importaron de Unitree RL Gym en la revisión `276801e46c5d433564f24658bac64f254b7d2d4b`. [Licencia de Unitree RL Gym](policy/LICENSE)
