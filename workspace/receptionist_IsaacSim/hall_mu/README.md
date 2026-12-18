# Hall MU en Isaac Sim

Desde la raíz del repositorio, con el entorno Conda `receptionist-isaacsim` instalado.

```bash
bash receptionist_IsaacSim/run_demo.sh --scenario hall --robot go2
bash receptionist_IsaacSim/run_demo.sh --scenario hall --robot g1
```

Pulsa **C** para alternar entre la cámara de seguimiento, la cámara frontal y una vista fija del hall. Añade `--demo` para ejecutar la prueba visible de marcha. Con el Go2 son los cuatro casos de la validación de MuJoCo, cada uno desde su propia posición. Con el G1 es una marcha por el pasillo principal.

El lanzador usa Isaac Sim 4.5 en Linux con RTX. En el primer inicio de Go2, descarga el modelo USD de Unitree del servidor de NVIDIA y verifica sus hashes. El Go2 camina en PhysX con la política Walk de `go2-paola`, por lo que la trayectoria puede desviarse ligeramente de la de MuJoCo.

Usa **W/S** para avanzar o retroceder, **A/D** para desplazarte lateralmente, **Q/E** para girar y **Espacio** para parar. El comando queda activo hasta pulsar otra tecla de movimiento o Espacio.

Con `--game-controls`, las flechas solo mandan movimiento mientras las mantienes pulsadas. Combina **↑/↓** con **←/→** para dirigir el giro mientras caminas y mantén **Espacio** para acelerar. La cámara de seguimiento gira con el robot. [Comandos y velocidades del modo con flechas](../../docs/launch_simulators.md#hall-mu-con-las-flechas)

## Recorrido real del mapeo 02

```bash
bash receptionist_IsaacSim/run_demo.sh --scenario hall --robot go2 --mapping-02
```

Reproduce los 109,56 segundos del recorrido a velocidad original. La cámara sigue al Go2 con detección de obstáculos por *raycast* y **C** cambia a la cámara frontal o al plano general. El movimiento de la base y las articulaciones se reproduce cinemáticamente a partir de la grabación, sin solapamientos con el mobiliario ni con la arquitectura ajustada al LiDAR.

El lanzador lee `mapping_02.npz` dentro de Isaac Sim. El archivo incluye la trayectoria convertida al sistema del hall y los ángulos de las 12 articulaciones del tema `/lowstate`. La exportación usa 60 muestras por segundo y alinea los relojes mediante la mediana de la diferencia entre el sello de odometría y el de recepción. Para regenerarla, ejecuta `python receptionist_IsaacSim/hall_mu/export_mapping_02.py` desde una copia de `go2-paola` con los datos de adquisición descargados y NumPy, SciPy, PyYAML, mcap y rosbags instalados. (El CSV original de trayectoria no está incluido en este paquete.)

## Validación

```bash
# Ejecutar los mismos cuatro casos sin ventana y comprobar los contactos
bash receptionist_IsaacSim/run_demo.sh --scenario hall --robot go2 --validate
bash receptionist_IsaacSim/run_demo.sh --scenario hall --robot g1 --validate

# Comprobar la reproducción del mapeo 02 sin ventana
bash receptionist_IsaacSim/run_demo.sh --scenario hall --robot go2 --mapping-02 --validate

# Capturas RTX del hall, la grada y la cafetería
bash receptionist_IsaacSim/run_demo.sh --scenario hall --robot go2 --validate --capture /tmp/hall-mu-capturas
```

## Escena y referencias

Abre [hall.usdc](hall.usdc) en Isaac Sim. La escena está en metros, con Z hacia arriba, y usa los archivos de [textures](textures/) mediante rutas relativas. Incluye las cámaras fijas de MuJoCo, la arquitectura del atrio, los aseos, las gradas, la recepción, la cafetería, las cristaleras y todas sus colisiones físicas. Todo el mobiliario y equipamiento discreto (sofás, sillones, mesas rectangulares y redondas, sillas, papeleras de reciclaje, máquinas de *vending*, tablón móvil, contenedor de recogida y postes) se instancia bajo `/World/Objects/` como referencias OpenUSD reutilizables desde [assets/objects](assets/objects/), cada una con su malla visual y sus colisionadores `UsdPhysics.CollisionAPI` propios.

La geometría parte del [USD de Hall MU de MuJoCo](../../environments/hall_mu/export/hall.usdc), que recoge las superficies ajustadas al LiDAR y la reconstrucción visual. La procedencia de las texturas fotográficas de los suelos, la madera, los rotulados y el mobiliario figura en el [manifiesto original](../../environments/hall_mu/config/textures.json). El letrero bilingüe de salida en Isaac Sim usa un recorte rectificado de `M093.jpeg` del lote `mobile-20261202T090857Z-1-001`. Los vídeos U01–U02 y V01–V04 sirvieron de referencia visual para comprobar las relaciones entre zonas, el acabado burdeos de los asientos, las gradas y la luz que entra por las cristaleras. La iluminación y la cámara frontal son aproximaciones visuales.

Para actualizar la geometría y los recursos de ambos simuladores sigue los [comandos de actualización de Hall MU](../../docs/launch_simulators.md#actualizar-hall-mu).
