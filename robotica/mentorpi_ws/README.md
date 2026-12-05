# Workspace base del MentorPi: lo que se usó y lo que cambiamos

[← Volver a Robótica](../README.md)

## Autoría

El workspace de ROS 2 del robot (`ros2_ws/src`) **no es de nuestra autoría**. Es el software que **Hiwonder** incluye con el MentorPi A1: drivers, controlador, SLAM, navegación, etc. Sus paquetes no declaran una licencia (`<license>TODO</license>`), así que **no lo redistribuimos** en este repositorio. Para obtenerlo, usa la imagen y la documentación oficiales de Hiwonder para el MentorPi.

Esta carpeta solo contiene lo nuestro:

- **`maps/`**: el mapa del laboratorio que construimos con SLAM.
- **`cambios/`**: parches (`.patch`) con las modificaciones que hicimos a los archivos de Hiwonder. Cada parche trae solo las líneas cambiadas y unas pocas líneas de contexto.

## Paquetes de Hiwonder que se usaron

| Paquete | Qué se usó |
|---|---|
| `driver/ros_robot_controller` | Comunicación con la placa: motores, servo de dirección y batería (`/ros_robot_controller/battery`) |
| `driver/controller` | `odom_publisher_node.py` (recibe `/controller/cmd_vel`), EKF (`ekf.yaml`) y odometría láser `rf2o_laser_odometry` |
| `peripherals` | Driver del LiDAR |
| `slam` | `slam.launch.py` y `map_save.py` para construir y guardar el mapa |
| `navigation` | `navigation.launch.py` con Nav2 (AMCL, planificador y controlador) |
| `simulations/mentorpi_description` | Modelo URDF y TF del robot |

No se usaron `multi`, `example`, `calibration` ni `yolov5_ros2`; este último fue de otra práctica.

## Cambios que hicimos

| Archivo | Cambio | Por qué |
|---|---|---|
| `navigation/config/nav2_params.yaml` | `use_astar: true` | Planificar con A* en vez de Dijkstra |
| | `robot_radius` 0.05 → 0.15 m; `inflation_radius` 0.05 → 0.45 m (global) y 0.35 m (local) | El radio original era menor que el robot real y las rutas pasaban pegadas a los racks |
| | `min_velocity` en x de −0.26 a 0.0 | Nav2 no da reversa; los retrocesos los hace nuestro nodo con la huella del robot |
| | `default_nav_to_pose_bt_xml` → `bt_solo_adelante.xml` | Árbol de comportamiento propio sin maniobras de reversa |
| `navigation/config/nav2_controller_teb.yaml` | `radius` 0.05 → 0.15, `min_obstacle_dist` 0.15 → 0.10, `max_vel_x_backwards` 0.02 | Huella real del robot y reversa casi nula |
| `slam/config/slam.yaml` | `scan_topic: scan_fixed` | Usar el scan corregido de `scan_fixer` |
| `driver/controller/config/ekf.yaml` | El EKF toma la velocidad de `rf2o` y deja de usar la odometría de ruedas | Las ruedas se deslizan; la odometría láser es más confiable |
| `driver/controller/controller/odom_publisher_node.py` | Velocidad mínima de 0.30 a 0.35 m/s, "patada" de arranque de 0.5 m/s y detección de atasco con `/odom_rf2o` | A baja velocidad los motores no vencen la fricción y el robot se quedaba parado |

### Aplicar los cambios

Desde la raíz del workspace de Hiwonder (la carpeta que contiene `src/`):

```bash
for p in /ruta/a/shakey-storage/robotica/mentorpi_ws/cambios/*.patch; do
  patch -p1 < "$p"
done
colcon build --packages-select navigation slam controller
```

### Mapa

```bash
cp maps/map_equipo2_lab*.* ~/ros2_ws/src/slam/maps/
```

| Mapa | Uso |
|---|---|
| `map_equipo2_lab` | Mapa original de SLAM. Con él **localiza AMCL**. |
| `map_equipo2_lab_edit` | Mapa editado: la mesa central es un bloque ocupado y se cerraron los huecos del contorno. Con él **planea A\*** (lo publica `mapa_planeo.launch.py` en `/map_planeo`). |

Ambos tienen la misma resolución (0.05 m) y el mismo origen (−4.05, −5.49).

## Pendiente de subir

- [ ] `bt_solo_adelante.xml`: el árbol de comportamiento propio. Está en `~/shared` del robot.
