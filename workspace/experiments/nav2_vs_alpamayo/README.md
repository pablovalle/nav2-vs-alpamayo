# Nav2 vs. Alpamayo en MuJoCo e Isaac Sim

El piloto mide la repetibilidad de cada controlador. La fase completa compara las tres configuraciones sobre los mismos casos con G1 y Go2 en University y Hall. Ejecuta los comandos desde la raíz de `receptionist` en la estación con MuJoCo, Isaac Sim y ROS. Para un servidor sin escritorio, sigue la [guía del despliegue Docker](../../deploy/nav2_vs_alpamayo/README.md).

| Configuración | Controlador | Escudo LiDAR |
| --- | --- | --- |
| `nav2` | Nav2 | `collision_monitor` y `people_tracker` |
| `alpamayo_pure` | Alpamayo RGB | Desactivado. Publica directamente en `/cmd_vel_safe` |
| `alpamayo_shield` | Alpamayo RGB | `collision_monitor` y `people_tracker` filtran `/cmd_vel` |

Alpamayo usa RGB (320×240, 5 Hz), pose y objetivo del sistema existente, y conserva las indicaciones del mapa semántico para guiarse hacia el destino. El modo puro carece de entradas LiDAR para el control. El observador sigue leyendo `/scan` para medir la distancia a obstáculos en las tres configuraciones. En Go2, el escudo utiliza un polígono fijo con las mismas dimensiones que el *footprint* de Nav2, ya que el *costmap* local no se ejecuta con Alpamayo.

## 1. Arrancar Alpamayo en la primera terminal

Con el entorno `alpamayo` y el modelo instalados, ejecuta:

```bash
conda activate alpamayo
python scripts/alpamayo_server.py --model nvidia/Alpamayo2-Edge-Robotics --embodiment indoor --port 8090
```

En otra terminal, `curl --fail http://127.0.0.1:8090/health` debe devolver `"status": "ok"`. Mantén el servidor activo durante las ejecuciones, incluso al reanudar. Las instrucciones para preparar el entorno de inferencia están en [docs/launch_simulators.md](../../docs/launch_simulators.md#1-instalación-única-del-entorno-de-alpamayo-requiere-python-312-y-gpu-cuda).

## 2. Construir y comprobar las suites

```bash
conda activate receptionist-isaacsim
python -m experiments.nav2_vs_alpamayo.build_suites
python -m experiments.nav2_vs_alpamayo.run_experiment --stage pilot --simulators mujoco isaacsim --dry-run > /tmp/rcpt-pilot-commands.txt
python -m experiments.nav2_vs_alpamayo.run_experiment --stage full --simulators mujoco isaacsim --reps 3 --adaptive-max-reps 5 --dry-run > /tmp/rcpt-full-commands.txt
```

El ejecutor activa `receptionist-mujoco` con `MUJOCO_GL=egl` o `receptionist-isaacsim-ros` con `RCPT_ISAAC_PYTHON` apuntando a `receptionist-isaacsim`, según el simulador. Busca primero los overlays del piloto previo. Usa `--mujoco-install`, `--isaacsim-install` o `--conda-root` para indicar instalaciones alternativas y `--g1-root` si los assets del G1 de MuJoCo están en otra ubicación. Los dry-runs validan los binarios, los catálogos y las suites, y escriben los comandos de las repeticiones. `CONDITIONAL` identifica el tramo adaptativo y `REPLAY` el comando de vídeo de MuJoCo. La falta de respuesta de `/health` se informa en el dry-run y bloquea la simulación efectiva con Alpamayo.

El builder conserva las 28 rutas dirigidas de University y las 42 de Hall y sus cinco escenarios `S0–S4`. El piloto toma una ruta de longitud media con al menos dos giros por entorno. Usa `--pilot-routes-per-env` para aumentar la muestra. La fase completa tiene 350 casos por robot y 2.100 configuraciones con los tres enfoques. El piloto predeterminado tiene 60 configuraciones y 600 repeticiones **por simulador**. Con ambos simuladores son 120 configuraciones y 1.200 repeticiones en el piloto, y 4.200 configuraciones en la fase completa.

La validación estática utiliza las rejillas de navegación y una huella circular conservadora de 0,36 m en ambas escenas. El builder comprueba que las dos copias del mapa SLAM de Hall coinciden. Ambos simuladores leen los mismos catálogos `RCPT_HALL_PLACES`, `RCPT_HALL_SITE_PARAMS` y `RCPT_MAINFLOOR_PLACES`. Cuando una colocación Source bloquea el paso, se usa el generador Source para recolocar los mismos muebles. El builder conserva los identificadores de ruta, registra los cambios en el manifest y prepara los catálogos de destinos de ambas escenas. Los catálogos permiten ajustar un destino dentro de su zona si su centro no deja espacio para la huella conservadora. La cota de llegada se limita a 180 s simulados y se puede ajustar con `--max-arrival-s`.

## 3. Ejecutar y analizar el piloto

Si ya aceptaste la licencia de Isaac Sim, exporta `OMNI_KIT_ACCEPT_EULA=YES` en la terminal de ejecución.

```bash
export OMNI_KIT_ACCEPT_EULA=YES
python -m experiments.nav2_vs_alpamayo.run_experiment \
  --stage pilot --simulators mujoco isaacsim --robots g1 go2 --envs g1_mainfloor hall_mu \
  --approaches nav2 alpamayo_pure alpamayo_shield --reps 10 \
  --alpamayo-url http://127.0.0.1:8090 --timeout-s 240

python -m experiments.nav2_vs_alpamayo.analyze_results --stage pilot
```

Por defecto se activan `--jobs auto`, `--isaacsim-jobs auto`, `--alpamayo-jobs auto` (calculados automáticamente a partir de CPU, RAM y VRAM de la GPU, sin desbordar VRAM) y `--video-mode outcome` (guarda **1 vídeo de `PASS` y 1 vídeo de `FAIL`** por configuración; si todas las repeticiones tienen el mismo resultado, guarda solo **1 vídeo**). Puedes sobreescribir cualquiera de estos parámetros explícitamente o filtrar escenarios con `--scenarios S0 S2 S4`.

La ejecución muestra el progreso en la terminal, con repeticiones terminadas y recuperadas, tiempo transcurrido y caso en curso. El total se ajusta cuando el protocolo adaptativo descarta repeticiones. Si rediriges la salida, el progreso se escribe en stderr en líneas normales.

`output_runs/pilot/pilot_report.md` compara los protocolos contra las diez repeticiones y recomienda el de menor coste que alcanza un 95 % de acuerdo medio en cada combinación de simulador y enfoque. `pilot_convergence.csv` conserva la probabilidad exacta por configuración, los errores de medianas, su cobertura y el coste. El análisis usa fallo como veredicto de referencia cuando hay empate 5–5.

## 4. Ejecutar y analizar la fase completa

Usa las opciones recomendadas por el informe del piloto. Ejemplo adaptativo:

```bash
python -m experiments.nav2_vs_alpamayo.run_experiment \
  --stage full --simulators mujoco isaacsim --robots g1 go2 --envs g1_mainfloor hall_mu \
  --approaches nav2 alpamayo_pure alpamayo_shield --reps 3 --adaptive-max-reps 5 \
  --video-mode first --alpamayo-url http://127.0.0.1:8090 --timeout-s 240

python -m experiments.nav2_vs_alpamayo.analyze_results --stage full --recompute-trajectories
```

Para ejecutar por bloques, usa filtros y conserva los mismos parámetros del protocolo y el mismo `--output-dir`. Por ejemplo, estos dos comandos cubren el experimento completo con un bloque por robot:

```bash
python -m experiments.nav2_vs_alpamayo.run_experiment --stage full --simulators mujoco isaacsim --robots g1 --reps 3 --adaptive-max-reps 5
python -m experiments.nav2_vs_alpamayo.run_experiment --stage full --simulators mujoco isaacsim --robots go2 --reps 3 --adaptive-max-reps 5
```

También puedes filtrar con `--simulators mujoco`, `--envs hall_mu` o `--approaches alpamayo_pure alpamayo_shield`. El valor predeterminado de `--simulators` incluye ambos. Los bloqueos permiten ejecutar bloques en paralelo con dominios DDS aislados. Para medir tiempos de pared comparables, ejecuta los bloques en serie en una misma GPU. La reanudación viene activada por defecto. Relanza el mismo comando tras interrumpirlo. La reanudación identifica cada fila por simulador, robot, enfoque, entorno, caso y repetición, incluidos `FAIL`, `TIMEOUT` y `ERROR`. Los CSV anteriores sin la columna `simulator` se leen como Isaac Sim y se actualizan al reanudar. Usa un directorio nuevo para repetir un protocolo completo o cambiar sus parámetros.

## Paralelizar desde una sola terminal

Añade `--jobs auto --isaacsim-jobs 1 --alpamayo-jobs 2` al comando del piloto o de la fase completa. Si ya hay una ejecución del mismo conjunto de casos, detenla con Ctrl+C y relanza el mismo comando con esos flags. El piloto recupera las filas ya escritas en el mismo `--output-dir`. Las repeticiones de un caso siguen en orden para evaluar correctamente el protocolo adaptativo.

```bash
python -m experiments.nav2_vs_alpamayo.run_experiment \
  --stage pilot --simulators mujoco isaacsim --reps 10 --timeout-s 300 \
  --jobs auto --isaacsim-jobs 1 --alpamayo-jobs 2
```

El ejemplo usa un timeout de 300 s. Al reanudar, conserva el que usaste al iniciar el piloto, junto con los demás parámetros del protocolo. `--jobs auto` toma la mitad de las CPU lógicas disponibles para el proceso. `--jobs 1` es el valor predeterminado para ejecuciones en serie. Los dos límites adicionales se aplican por invocación. En particular, el límite de Alpamayo abarca los dos simuladores y ambos modos del controlador. MuJoCo con Nav2 puede ocupar los demás huecos. Aumenta el límite de Alpamayo o de Isaac Sim si se mantiene el rendimiento y la GPU tiene margen. Para comparar tiempos de pared sin carga concurrente, usa una ejecución en serie.

## Resultados y métricas

Cada fase genera `runs.csv` y las carpetas `trajectories/`, `videos/` y `logs/`, organizadas por simulador, robot, enfoque y entorno. `--video-mode outcome` *(predeterminado)* conserva como máximo un MP4 de `PASS` (`*_pass.mp4`) y uno de `FAIL` (`*_fail.mp4`) por configuración —o uno solo si todas las repeticiones coinciden—, dejando de grabar vídeo en cuanto ambos resultados quedan cubiertos. `--video-mode first` guarda MP4 solo en la primera repetición y `--video-mode none` desactiva vídeo. MuJoCo reconstruye el vídeo a 960×540 y 20 fps desde una traza y usa FFmpeg con un tiempo límite independiente de la navegación. Los errores del replay se registran en `video_error` y conservan el veredicto de navegación. Las trayectorias se escriben durante el escort y mantienen la cabecera incluso si la ejecución falla antes de recibir odometría. `video_error` identifica grabaciones solicitadas sin MP4 finalizado.

El SPL usa la estimación A* del caso como longitud de referencia y el éxito de la llegada como indicador. El progreso mide la reducción de la distancia directa al objetivo. La distancia a muebles usa la distancia XY exacta de la trayectoria lineal por tramos a cada OBB cerrado, menos el radio del robot. Un valor negativo indica solapamiento de esa huella. Los mínimos de LiDAR se miden desde el sensor y dependen de su altura. Las muestras de entrada en zonas restringidas están disponibles cuando Nav2 publica la máscara de University. Las cuasi-colisiones se cuentan sobre la rejilla de 10 Hz. Las derivadas usan Savitzky–Golay con cinco muestras cuando están disponibles. `stuck_ratio` es un porcentaje de tiempo observado por debajo de 0,05 m/s. Una métrica vacía indica que no se pudo observar o no aplica.

La fase completa escribe `summary_overall.csv`, `summary_by_scenario.csv`, `summary_by_env.csv`, `paired_comparisons.csv` y `report.md`. El análisis pareado compara los enfoques dentro de cada simulador y los dos simuladores por robot y enfoque. Usa un voto por configuración para el acuerdo, κ de Cohen y McNemar exacto, y medianas por configuración para Wilcoxon y Â₁₂. `--recompute-trajectories` usa las trayectorias y la copia del manifest del experimento, sin modificar `runs.csv`.

```bash
python -m unittest discover -s experiments/nav2_vs_alpamayo/tests -v
```
