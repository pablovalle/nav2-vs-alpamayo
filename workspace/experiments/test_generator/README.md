# Automatic Source Test Generator (Modo 2)

Generador determinista de **casos de prueba Source** para la evaluación multi-fidelidad (*Multi-fidelity assessment of the sim-to-real gap in robot test oracles*), separado del futuro generador de *Follow-ups* (`MR1–MR5`).

No modifica ningún entorno: lee en modo solo lectura los mapas/escenas existentes (`src/rcpt_bringup/maps/g1_mainfloor*` y `environments/hall_mu/`).

## Estructura

- `hall_mu_places.yaml`: definición de las **7 zonas** de `hall_mu` (`reception`, `bleachers`, `toilets`, `cafe`, `vending_machines`, `lounge`, `rear_entry`), con nombres `en / es / eu`.
- `maps.py`: carga de zonas y rejillas de ocupación (`0.10 m/celda`) para `g1_mainfloor` (G1) y `hall_mu` (Go2).
- `planner.py`: inflación conservadora del radio del robot, A* 8-conectado, extracción de métricas geométricas de ruta y validador de factibilidad (ningún objeto invade paredes, se solapa con otro ni rompe la conectividad A* de la ruta).
- Cinco escenarios por ruta con mobiliario propio de cada entorno.
  - S0 conserva la escena base sin obstáculos añadidos.
  - S1 coloca un sofá de University o un sillón de Mu Hall.
  - S2 usa una mesa baja y un taburete de University, o una papelera y una silla de Mu Hall, para crear un eslalon.
  - S3 prueba un obstáculo bajo o estrecho, con una mesa baja de University o un poste de fila de Mu Hall.
  - S4 estrecha el paso con una mesa alta y un taburete de University, o una mesa redonda y una silla de Mu Hall.
- `generate_sources.py`: CLI principal que genera:
  - `output/source_suite_<map>.json`: Incluye el identificador de cada mueble para que ambos simuladores carguen su asset nativo. Compatible con `rcpt_mujoco/suite.py` y `rcpt_isaacsim/suite.py`.
  - `output/source_manifest_<map>.json`: metadatos completos por caso (`scenario_id`, `route_features`, `mr1_reverse_case_id`, `asset`, oráculos y métricas `time_to_goal`, `trajectory`, `collisions`) listo para el futuro generador de *Follow-ups*.
  - `output/summary.json`: resumen agregado de conteos y factibilidad.
  - `output/plots/*.png` *(opcional con `--plot`)*: planos 2D para inspección visual.
- `tests/test_source_generator.py`: tests unitarios de conteos (`140` G1 + `210` Go2 = `350`), simetría bidireccional, 100 % factibilidad A*, determinismo y compatibilidad de esquema.

## Cómo ejecutarlo

Desde la raíz del repositorio (en un entorno con `numpy`, `pyyaml` y opcionalmente `mujoco` / `scipy` / `matplotlib`, p. ej. `conda activate receptionist-isaacsim`):

```bash
# Generar los 350 casos Source (140 G1@g1_mainfloor + 210 Go2@hall_mu) + planos 2D
python -m experiments.test_generator.generate_sources --seed 42 --plot

# Si prefieres coordenadas explícitas (x_m, y_m, yaw_deg) en vez de nombres de zona:
python -m experiments.test_generator.generate_sources --seed 42 --pose-mode coords

# Pasar los tests de verificación del generador
pytest experiments/test_generator/tests/test_source_generator.py -v
```
