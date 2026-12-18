# Notas originales de despliegue (Español)

Este apéndice conserva la guía de despliegue original. Las referencias a
`deploy/nav2_vs_alpamayo` corresponden al directorio `docker/` de este paquete, y
`experiments/nav2_vs_alpamayo` corresponde al árbol `workspace/experiments/nav2_vs_alpamayo`
incluido en el paquete (o a `scripts/` + `suites/`). Para la guía operativa actual en inglés,
véase [`README.md`](README.md).

## Un Dockerfile y un volumen de trabajo

El build es 100% autocontenido: copia el árbol local `workspace/` incluido en el repositorio
(`src/`, `receptionist_mujoco/`, `receptionist_IsaacSim/`, `environments/`, `experiments/`,
`deploy/`, más `scripts/`, `suites/` y los archivos de `docker/`). No hace falta ningún token de
GitHub ni repositorio privado. El código y las dependencias se quedan en la imagen.

```bash
docker build \
  --build-arg HOST_UID=$(id -u) --build-arg HOST_GID=$(id -g) \
  -t receptionist-study -f docker/Dockerfile .
docker run --init -it --gpus all --shm-size=4g --name receptionist-study \
  -e ISAAC_EULA_ACCEPTED=YES -e HF_TOKEN="$HF_TOKEN" \
  -v TU_VOLUMEN:/workspace receptionist-study bash
```

Para actualizar el código en un build posterior, basta con editar los archivos en `workspace/`
y reconstruir la imagen. Usa `ISAAC_EULA_ACCEPTED=YES` si aceptaste la licencia de NVIDIA.
[Licencia de NVIDIA](https://www.nvidia.com/en-us/agreements/enterprise-software/nvidia-software-license-agreement/)

Sustituye `TU_VOLUMEN` por el volumen que ya usas o por la ruta absoluta de un montaje existente
con permiso de escritura. Si necesitas ajustar el propietario que usa la imagen, pasa
`--build-arg HOST_UID=...` y `--build-arg HOST_GID=...` al build. Dentro de Bash, opcionalmente
exporta `HF_TOKEN` (token de lectura para `nvidia/Alpamayo2-Edge-Robotics`; el modelo es público,
así que no es obligatorio, pero evita límites de tasa de Hugging Face) y ejecuta:

```bash
read -rsp 'Token de Hugging Face (opcional): ' HF_TOKEN; printf '\n'
export HF_TOKEN
receptionist check-isaac
receptionist pilot
```

## Alternativa con Docker Compose

Compose crea dos servicios. `experiment` ejecuta MuJoCo e Isaac Sim 4.5 en modo headless y
compila el overlay ROS. `alpamayo` sirve el modelo en la red privada de Compose. La compilación
prepara las suites y descarga los assets del G1 y el Go2 que faltan en Git. Conda vive dentro de
las imágenes.

```bash
docker compose -f docker/compose.yaml config --quiet
docker compose -f docker/compose.yaml build
docker compose -f docker/compose.yaml run --rm --no-deps experiment check-isaac
docker compose -f docker/compose.yaml up -d --wait --wait-timeout 1800 alpamayo
docker compose -f docker/compose.yaml run --rm --no-deps experiment run --stage pilot --dry-run > /tmp/rcpt-pilot-commands.txt
docker compose -f docker/compose.yaml up -d experiment
docker compose -f docker/compose.yaml logs -f experiment
docker compose -f docker/compose.yaml run --rm --no-deps experiment analyze --stage pilot
```

Para la fase completa, aplica la política de repeticiones recomendada por el informe. Ejemplo
adaptativo:

```bash
docker compose -f docker/compose.yaml run -d --name rcpt-study-full experiment run \
  --stage full --simulators mujoco isaacsim --reps 3 --adaptive-max-reps 5 \
  --timeout-s 2400 --jobs auto --isaacsim-jobs 1 --alpamayo-jobs 2 --video-mode first
docker logs -f rcpt-study-full
```

Para reanudar ese contenedor detenido, usa `docker start rcpt-study-full`. Para analizarlo:

```bash
docker compose -f docker/compose.yaml run --rm --no-deps experiment analyze --stage full --recompute-trajectories
```

[Protocolo, métricas y opciones del experimento](../data/DATA_DICTIONARY.md)
