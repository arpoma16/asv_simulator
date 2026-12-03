# asv_simulator

Paquete ROS 2 (`ament_cmake`) con el **mundo simulado**: Gazebo Sim 8 (Harmonic), modelos de
vehículos, sensores, mundos, bridges ROS-Gazebo y TF. No contiene control: eso vive en el repo
hermano `vessel_system`. Los dos solo se comunican por topics ROS 2.

- Entorno: ROS 2 Humble + Gazebo Harmonic, dentro del contenedor `uvs_system`
  (ver `uvs_system_docker`). El paquete se compila en el overlay `/root/usv_ws`.
- Este clon es un **fork** de `gianmariacaprioli/asv_simulator`. Ver "Sincronizar con el repo principal".

## Estructura

| Ruta | Contenido |
|---|---|
| `launch/sim.launch.py` | Orquestador: servidor Gazebo, GUI, bridge de `/clock`, spawn opcional de cada vehículo, RViz |
| `launch/spawn_*.launch.py` | Un vehículo cada uno: `nautilus`, `tug_boat`, `uav` (x500), `uuv`, `durius`. Crean la entidad y su bridge |
| `launch/vehicle_tf.launch.py` | TF de cada vehículo (odometría -> frames, `robot_state_publisher`) |
| `worlds/` | `ocean_world`, `cadiz_bay`, `viana_port` (`.sdf`) y mapas de profundidad |
| `models/` | Vehículos y objetos (`nautilus_vessel`, `tug_boat`, `x500`, `uuv_bluerov2_heavy`, `durius`, `a36_ocean_infinity`, `floating_windturbine`...) y terreno |
| `plugins/generic_motor/` | Plugin C++ `GenericMotorModel` (motores). Lo usan nautilus, tug_boat y el UUV |
| `hooks/` | Environment hooks de ament (ver abajo) |
| `scripts/` | Utilidades Python (sonar virtual, odometría a TF, frame global) |
| `urdf/`, `configs/`, `map/` | URDF, RViz/SLAM, mapa de ocupación |

`recap_structure_and_problems.txt` es **antiguo** (habla de Jazzy y de `vessel_v2`): no te fíes de él.

## Convenciones de nombres

- Cada vehículo tiene una **entidad** de Gazebo y un **namespace** ROS. Normalmente coinciden
  (`tug_boat`, `x500`...), pero el Nautilus es la excepción: entidad `nautilus_vessel`, namespace
  `nautilus` (`/nautilus/odometry`, `/nautilus/command/motor_speed`, `/nautilus/joint_states`).
  El mapeo está en `vessel_system/surface_models.py` (`model_namespace`).
- Sensores: `/<namespace>/gps/fix`, etc. El Nautilus tiene GPS desde nuestros cambios; su
  control **no** lo usa (navega por odometría).
- DURIUS y el aerogenerador flotante no son robots, pero upstream (`aa15bf4`) les añadió `navsat`
  e `imu` con su bridge (`/durius/gps/fix`, `/floating_windturbine/gps/fix`...). Se conservan tal
  cual, como en el proyecto principal; nada los consume todavía.
- `vessel_v2` se renombró a `tug_boat` en upstream (commit `29860d7`). Ya no existe ese nombre.
- Antes de afirmar un nombre de topic, compruébalo con `ros2 topic list` o leyendo el
  `spawn_*.launch.py`: han cambiado varias veces.

## Variables de Gazebo: hooks de ament

`GZ_SIM_RESOURCE_PATH` (models) y `GZ_SIM_SYSTEM_PLUGIN_PATH` (`lib`, donde se instala el plugin)
las pone `hooks/*.dsv.in`, registrados en `CMakeLists.txt` con `ament_environment_hooks` **antes**
de `ament_package()`. Ya no las define `sim.launch.py`.

- Hay que hacer `source install/setup.bash` (en el contenedor lo hace `env.sh` en cada shell).
- Cambiar los hooks o el `CMakeLists.txt` **requiere recompilar**; `--symlink-install` no basta.
- Estado: commiteados, pero **pendientes de verificar en vivo** al escribir esto.

## Al editar

- Nuevo sensor: añadir `<sensor>` en el `model.sdf`, el bridge en el `spawn_*.launch.py`, y
  comprobar que el mundo tiene el plugin de ese sistema (el GPS necesita `NavSat` y
  `<spherical_coordinates>` en el `.sdf` del mundo).
- Validar un SDF: `gz sdf -k models/<modelo>/model.sdf`. Es una comprobación estática: no demuestra
  que el topic publique. Eso se mide con la simulación corriendo (`ros2 topic hz`).
- **`launch/__pycache__/*.pyc` está versionado en upstream.** No uses `git add -A`: añade los
  archivos uno a uno. Si ejecutar Python modificó un `.pyc`, restáuralo con `git checkout -- <ruta>`.
- Commits en formato convencional (`feat(...)`, `fix(...)`, `build:`...), sin atribución de IA.

## Ramas y sincronización

Es un fork con rama de trabajo `work`. El flujo para traer lo nuevo de Gianmaria es personal y
vive fuera del repo, en el `CLAUDE.md` de la carpeta padre (`workspace/`).
