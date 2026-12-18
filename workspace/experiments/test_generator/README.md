# Automatic Source Test Generator (Modo 2)

Generador determinista de **casos de prueba Source** para la evaluación multi-fidelidad (*Multi-fidelity assessment of the sim-to-real gap in robot test oracles*), separado del futuro generador de *Follow-ups* (`MR1–MR5`).

No modifica ningún entorno: lee en modo solo lectura los mapas/escenas existentes (`src/rcpt_bringup/maps/g1_mainfloor*` y `environments/hall_mu/`).

## Estructura

- `hall_mu_places.yaml`: definición de las **7 zonas** de `hall_mu` (`reception`, `bleachers`, `toilets`, `cafe`, `vending_machines`, `lounge`, `rear_entry`), con nombres `en / es / eu`.
- `maps.py`: carga de zonas y rejillas de ocupación (`0.10 m/celda`) para `g1_mainfloor` (G1) y `hall_mu` (Go2).
- `planner.py`: inflación conservadora del radio del robot, A* 8-conectado, extracción de métricas geométricas de ruta y validador de factibilidad (ningún objeto invade paredes, se solapa con otro ni rompe la conectividad A* de la ruta).
- `scenarios.py`: **8 escenarios Modo 2 por ruta (`S0–S7`)** usando exclusivamente **mobiliario nativo real** ya existente en cada entorno:
  - `S0`: Mapa nominal limpio
  - `S1`: Obstáculo individual en tramo recto (`cafe_stool` en `g1_mainfloor`; `hall_recycling_bin` en `hall_mu`)
  - `S2`: Clúster de 2–3 asientos sacados al paso (`cafe_stool` en `g1_mainfloor`; `hall_chair` en `hall_mu`)
  - `S3`: Sofá / sillón rotado ~35–48° (`lounge_sofa` en `g1_mainfloor`; `hall_armchair` en `hall_mu`)
  - `S4`: Mesa desplazada estrechando el paso (`cafe_table` en `g1_mainfloor`; `hall_round_table` en `hall_mu`)
  - `S5`: Chicane / slalom en S (`lounge_table + cafe_stool` en `g1_mainfloor`; `hall_recycling_bin + hall_chair` en `hall_mu`)
  - `S6`: Obstáculo de perfil bajo o sección fina (`lounge_table` 42,6 cm en `g1_mainfloor`; `hall_queue_post` en `hall_mu`)
  - `S7`: Bloqueo parcial forzando desvío (`cafe_table + cafe_stool` en `g1_mainfloor`; `hall_round_table + hall_chair` en `hall_mu`)
- `generate_sources.py`: CLI principal que genera:
  - `output/source_suite_<map>.json`: 100 % compatible con el esquema estricto de `rcpt_mujoco/suite.py` y `rcpt_isaacsim/suite.py`.
  - `output/source_manifest_<map>.json`: metadatos completos por caso (`scenario_id`, `route_features`, `mr1_reverse_case_id`, `asset`, oráculos y métricas `time_to_goal`, `trajectory`, `collisions`) listo para el futuro generador de *Follow-ups*.
  - `output/summary.json`: resumen agregado de conteos y factibilidad.
  - `output/plots/*.png` *(opcional con `--plot`)*: planos 2D para inspección visual.
- `tests/test_source_generator.py`: tests unitarios de conteos (`224` G1 + `336` Go2 = `560`), simetría bidireccional, 100 % factibilidad A*, determinismo y compatibilidad de esquema.

## Cómo ejecutarlo

Desde la raíz del repositorio (en un entorno con `numpy`, `pyyaml` y opcionalmente `mujoco` / `scipy` / `matplotlib`, p. ej. `conda activate receptionist-isaacsim`):

```bash
# Generar los 560 casos Source (224 G1@g1_mainfloor + 336 Go2@hall_mu) + planos 2D
python -m experiments.test_generator.generate_sources --seed 42 --plot

# Si prefieres coordenadas explícitas (x_m, y_m, yaw_deg) en vez de nombres de zona:
python -m experiments.test_generator.generate_sources --seed 42 --pose-mode coords

# Pasar los tests de verificación del generador
pytest experiments/test_generator/tests/test_source_generator.py -v
```
