# Piloto de no determinismo en MuJoCo e Isaac Sim

El piloto toma las suites Source S0–S4 y ejecuta los mismos casos con Nav2 en ambas fidelidades. Selecciona una ruta por entorno cercana a la mediana de longitud y con al menos dos giros. Con varias rutas, selecciona una por estrato de longitud. Por defecto son **10 casos × 10 repeticiones × 2 simuladores = 200 ejecuciones**. El generador Source conserva su conjunto de 350 casos.

## Preparar y construir

Ejecuta los comandos desde la raíz de `receptionist`. El piloto nativo usa Linux, los entornos Conda existentes y, para Isaac Sim, una GPU compatible y la aceptación de la licencia de NVIDIA. Usa `receptionist-isaacsim` para construir las suites y para el análisis. Ese entorno aporta PyYAML y SciPy.

```bash
source "$HOME/miniconda3/etc/profile.d/conda.sh"
conda activate receptionist-isaacsim
python -m experiments.nondeterminism_pilot.build_pilot_suite
```

Para elegir una ruta explícita, usa el formato `ENTORNO:ORIGEN->DESTINO`. Si omites un entorno, sigue su selección automática.

```bash
python -m experiments.nondeterminism_pilot.build_pilot_suite \
  --route-ids 'g1_mainfloor:lounge->toilets' 'hall_mu:rear_entry->reception'
```

Prepara los overlays ROS para la versión de `Intent.msg` y los nodos de esta rama. Estos comandos compilan paquetes sin iniciar simuladores ni cambiar tus instalaciones de trabajo.

```bash
pilot="$PWD/experiments/nondeterminism_pilot/output"
conda activate receptionist-mujoco
colcon --log-base "$pilot/ros-mujoco/log" build \
  --base-paths src receptionist_mujoco/src \
  --build-base "$pilot/ros-mujoco/build" --install-base "$pilot/ros-mujoco/install"

conda activate receptionist-isaacsim-ros
colcon --log-base "$pilot/ros-isaacsim/log" build \
  --base-paths src \
  --build-base "$pilot/ros-isaacsim/build" --install-base "$pilot/ros-isaacsim/install"
```

Si tienes overlays actualizados en otras ubicaciones, indica `--mujoco-install` y `--isaacsim-install`. Si el G1 está en otra ubicación, indica `--g1-root`.

## Comprobar y ejecutar

```bash
conda activate receptionist-isaacsim
python -m experiments.nondeterminism_pilot.run_pilot \
  --simulators mujoco isaacsim --envs g1_mainfloor hall_mu \
  --reps 10 --nlu-backend rule --timeout-s 240 \
  --output-dir experiments/nondeterminism_pilot/results --dry-run
```

`--dry-run` prepara los JSON de entrada, comprueba los entornos y resuelve las suites con los paquetes de cada simulador. Imprime los comandos pendientes. Las ejecuciones reales usan el mismo comando sin `--dry-run`. Para Isaac Sim, establece `OMNI_KIT_ACCEPT_EULA=YES` si has aceptado la licencia de NVIDIA.

Puedes ejecutar los simuladores por separado, uno después del otro o en dos terminales. Usa el mismo manifiesto, opciones y directorio de resultados.

```bash
python -m experiments.nondeterminism_pilot.run_pilot --simulators mujoco --resume
python -m experiments.nondeterminism_pilot.run_pilot --simulators isaacsim --resume
```

Cada repetición llama al runner nativo con un caso, sin visor ni vídeo, con NLU `rule` y registro de trayectoria. El G1 de MuJoCo usa odometría ideal y escaneo planar. Hall usa el L1 simulado de Go2 en MuJoCo y el láser de Isaac Sim. La cámara de profundidad está desactivada en el piloto. La semilla de MuJoCo queda fija. Estas decisiones permiten estudiar repeticiones del mismo caso y se deben conservar al comparar fidelidades.

El ejecutor asigna un dominio DDS de localhost por combinación, con dominios estables al lanzar las dos fidelidades por separado. `--domain-base` permite reservar otro rango dentro de 0–232. Si el diseño supera el rango, reduce `--reps` o lanza pilotos más pequeños con manifiestos y carpetas distintos. Usa ejecución secuencial para medir tiempos de pared comparables bajo la misma carga. El timeout mide desde el arranque del runner y reserva una ventana para la limpieza. El etiquetado de los subprocesos permite limpiar solo los procesos de esa repetición, incluidos los workers de Isaac Sim en otra sesión.

`pilot_runs.csv` se actualiza al terminar cada repetición. Al reanudar, las filas registradas se omiten, incluidos los errores y timeouts. Los logs, las trayectorias y los CSV nativos se guardan bajo `results/artifacts/`. Usa otro directorio para un protocolo nuevo o para repetir toda la campaña con `--no-resume`.

## Cómo se ejecuta Hall

El runner de MuJoCo delega `hall_mu` en `environments/hall_mu/navigation/hall.launch.py`. El lanzador conserva el mapa Nav2 y compone el MJCF temporal con `compatible_scene`. Los obstáculos JSON entran por `objects_file` y el mismo constructor de mobiliario de las suites de MuJoCo. La escena estática sigue en su ubicación original. El runner y el observador existentes registran las métricas y aplican el oráculo del caso.

Los nombres de las zonas Source y sus poses se conservan en un catálogo experimental generado por `build_pilot_suite`. Ambos simuladores cargan ese catálogo y la misma lista de destinos permitidos mediante `RCPT_HALL_PLACES` y `RCPT_HALL_SITE_PARAMS`. El mapa de ocupación de Nav2 sigue siendo el del Hall y el catálogo del piloto solo cambia los destinos semánticos. Los obstáculos son físicos y se detectan con el escáner de cada simulador. El esquema de objetos de las suites serializa tipos y dimensiones. Los renders de referencia del generador Source usan las mallas nativas.

## Analizar y verificar

```bash
conda activate receptionist-isaacsim
python -m experiments.nondeterminism_pilot.analyze_pilot \
  --input experiments/nondeterminism_pilot/results/pilot_runs.csv
python -m unittest discover -s experiments/nondeterminism_pilot/tests -p test_pilot.py -v
```

El análisis escribe el resumen por caso, la convergencia exacta y los resultados pareados en CSV. `pilot_report.md` incluye tablas en inglés y una recomendación para el paper. Para el voto se usa la referencia de las repeticiones 1–10 y un empate 5–5 se resuelve como fallo. La estimación enumera subconjuntos sin reemplazo. El protocolo adaptativo enumera además las dos repeticiones adicionales cuando las tres iniciales discrepan. Las ejecuciones con errores de infraestructura quedan fuera del denominador de `pass_rate`. Los timeouts cuentan como fallos. Las medianas de llegada se calculan con las llegadas observadas y se informa la cobertura.

Como criterio descriptivo para el piloto, el informe recomienda el protocolo más económico con al menos un 95 % de coincidencia con el voto de diez repeticiones por simulador. También informa el menor presupuesto fijo con error relativo medio de mediana de llegada de hasta 10 % y cobertura de al menos 90 %. Los resultados del piloto y la comparación entre simuladores se calculan con grupos completos de diez. Las conclusiones son condicionales a las rutas seleccionadas y a esa referencia.
