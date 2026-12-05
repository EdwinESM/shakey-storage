# Módulo de Robótica — Robot Móvil Autónomo (AMR)

[← Volver al README principal](../README.md)

Paquete de ROS 2 para el AMR del almacén inteligente **Shakey Storage**. El robot recibe órdenes de logística por MQTT, navega con Nav2 entre estaciones y decide cuándo ir a cargar según su batería.

---

## 1. Descripción

**Responsable:** Edwin Emmanuel Salazar Meza

Desarrollé el software que convierte al robot en un elemento del almacén: recibe una orden (por ejemplo, *recoger en S1 y entregar en D2*), revisa si le alcanza la batería, navega a cada estación, espera la confirmación del operador y reporta su estado en todo momento.

### 1.1 Plataforma

- **Robot:** Hiwonder MentorPi A1, con dirección tipo Ackermann (no gira sobre su eje).
- **Cómputo:** Raspberry Pi 5 con ROS 2.
- **Sensores:** LiDAR 2D, IMU y encoders.
- **Batería:** 2S Li-ion, que se lee en mV en `/ros_robot_controller/battery`.
- **Navegación:** Nav2 con AMCL para la localización y A* como planificador global.
- **Visualización:** Foxglove.

### 1.2 Mapa del almacén

El mapa se construyó con SLAM. La mesa central es de estructura delgada y el LiDAR la ve con huecos, así que se editó el mapa para marcarla como bloque ocupado. Se usan **dos mapas** al mismo tiempo:

- **AMCL** localiza con el mapa **original** (`map_equipo2_lab`), que coincide con lo que realmente ve el LiDAR.
- **A\*** planea con el mapa **editado** (`map_equipo2_lab_edit`), publicado en `/map_planeo` por `mapa_planeo.launch.py`, para que ninguna ruta pase por debajo de la mesa.

| Mapa original (SLAM) | Mapa editado (planeación) |
|:---:|:---:|
| <img src="docs/img/mapa_original.png" width="260"> | <img src="docs/img/mapa_editado.png" width="200"> |

<p align="center">
  <img src="docs/img/navegacion_foxglove.png" width="380"><br>
  <em>Navegación en Foxglove: mapa de costos inflado y ruta de A* rodeando el bloque central.</em>
</p>

### 1.3 Estaciones

Los nombres son los mismos que usan Optix y Node-RED. Coordenadas en el marco `map`:

| Estación | Tipo | x [m] | y [m] |
|---|---|---|---|
| S1 | Recogida | 4.960 | 2.764 |
| S2 | Recogida | 3.682 | 7.750 |
| D1 | Entrega | 0.617 | 5.223 |
| D2 | Entrega | 0.570 | 3.340 |
| C1 | Cargador (origen, el robot arranca aquí) | 0.000 | 0.000 |

### 1.4 Arquitectura

```mermaid
flowchart LR
    NR[Node-RED / Optix] -- "cmd/*  (MQTT)" --> MQ[mision_mqtt.py<br/>nodo ROS 2]
    MQ -- "mision/estado, evento, alerta" --> NR
    MQ <--> CORE[mision_core.py<br/>máquina de estados]
    CORE --> BAT[bateria.py<br/>SOC filtrado]
    MQ -- "NavigateToPose / ComputePathToPose" --> NAV[Nav2 + AMCL]
    LIDAR[/scan_fixed/] --> MQ
    ODOM[/odom/] --> MQ
    BATT[/ros_robot_controller/battery/] --> MQ
    MQ -- "/controller/cmd_vel<br/>(maniobras)" --> ROBOT[MentorPi A1]
```

| Archivo | Función |
|---|---|
| `mision_mqtt.py` | Nodo de ROS 2. Conecta MQTT con Nav2, ejecuta las maniobras (media vuelta y retroceso) y mantiene la pose "anclada" mientras el robot está detenido. |
| `mision_core.py` | Lógica de misión **sin ROS**: protocolo de órdenes, energía, carga y modo autónomo. Es una máquina de estados que avanza con `tick()`, por lo que se puede probar con un simulador de navegación. |
| `bateria.py` | Curva voltaje → % y filtro de media móvil. |
| `logistica_auto.py` | Versión anterior de prueba, sin MQTT: ciclo autónomo de tareas con decisión de energía por voltaje. |
| `mapa_planeo.launch.py` | Segundo `map_server` con el mapa editado para planear. |

### 1.5 Gestión de energía

**Estado de carga (SOC).** Sale del voltaje filtrado con una media móvil de 100 muestras:

```
SOC = 0 %                                si V < 6400 mV
SOC = (V − 6400) / (8200 − 6400) · 100   entre ambos
SOC = 100 %                              si V > 8200 mV
```

- Para **decidir** se usa el menor valor entre la ventana larga (100 muestras) y una ventana corta (20 muestras), porque con el robot en marcha la ventana larga va atrasada.
- Con el cargador conectado, el voltaje se lee unos 120 mV más alto, así que ese offset se resta.

**Decisión antes de aceptar una orden.** Se calcula con A* (`ComputePathToPose`) la distancia total *posición actual → origen → destino → C1*:

```
necesario[%] = k · L_total + fijo · n_tramos + reserva
               k = 1.11 %/m,  fijo = 0.5 %/tramo,  reserva = 20 %
```

- Si `SOC ≥ necesario`, va directo a la estación de origen.
- Si no alcanza, avisa, va a C1, carga hasta la meta y luego cumple la orden.
- Si en marcha la batería llega al nivel crítico, aborta el tramo y va a cargar.

### 1.6 Protocolo MQTT

Prefijo: `shakey/real/amr/1`

**Entradas (`<prefijo>/cmd/...`):**

| Tópico | Ejemplo de payload | Acción |
|---|---|---|
| `cmd/orden` | `{"order_id": "42", "origin": "S1", "destination": "D2"}` | Nueva orden de traslado |
| `cmd/confirma` | `{"order_id": "42", "tipo": "RECOGIDA"}` o `"ENTREGA"` | El operador confirma que cargó o descargó el material |
| `cmd/cancelar` | `{"order_id": "42"}` | Cancela la orden actual |
| `cmd/modo` | `{"autonomo": true}` | Activa o desactiva el modo autónomo |
| `cmd/cargar` | `{}` | Manda el robot a cargar |
| `cmd/cargado` | `{}` | Da la carga por terminada |
| `cmd/desconectado` | `{}` | Avisa que ya se quitó el cable del cargador |
| `cmd/stop` | `{"motivo": "MANUAL"}` | **Paro**: frena y congela todo |
| `cmd/reanudar` | `{}`, `{"estacion": "C1"}` o `{"x": 1.0, "y": 2.0, "yaw": 0.0}` | Continúa lo que estaba haciendo |

**Salidas (`<prefijo>/mision/...`):**

- `mision/estado` (retenido): estado, SOC, mV, pose, orden activa y si está cargando.
- `mision/evento`: `ORDEN_ACEPTADA`, `LLEGO_ORIGEN`, `ORDEN_COMPLETA`, `CARGA_INICIO`, `DETENIDO`, `REANUDADO`, etc.
- `mision/alerta`: `BATERIA_BAJA`, `BATERIA_CRITICA`, `NAV_FALLO`, `ROBOT_DETENIDO`, `LOC_DUDOSA`, `DESCONECTAR_CARGADOR`, etc.
- `mision/estaciones` (retenido): la tabla de estaciones.

**Estados principales:** `LIBRE`, `YENDO_A_ORIGEN`, `ESPERANDO_RECOGIDA`, `YENDO_A_DESTINO`, `ESPERANDO_ENTREGA`, `YENDO_A_CARGAR`, `CARGANDO`, `ESPERANDO_DESCONEXION`, `AUTO_YENDO`, `DETENIDO`, `FALLO`.

### 1.7 Paro y reanudación (versión del 3 de diciembre)

- **`cmd/stop`**
  - Cancela la meta de Nav2 y publica velocidad cero a 20 Hz durante 1 s.
  - Congela la orden, el modo autónomo y la carga, y pasa a `DETENIDO`.
  - Mientras está detenido, rechaza órdenes nuevas e ignora confirmaciones.
  - El "ancla" re-publica su última pose para que la deriva de la IMU no lo mueva en el mapa.
- **`cmd/reanudar`**
  - Si se indica una estación o una pose, primero fija la pose ahí.
  - Después relocaliza con AMCL sin moverse.
  - Solo si la covarianza en x/y queda por debajo de 0.05 m², retoma lo que estaba haciendo. Los tiempos de espera no cuentan la pausa y la ruta se vuelve a planear desde donde quedó.
  - Si la localización queda dudosa, sigue detenido y publica la alerta `LOC_DUDOSA`.

### 1.8 Corrección del LiDAR (`scan_fixer`)

El LiDAR LD19 del MentorPi da dos problemas con el software de Hiwonder:

1. Cada vuelta trae un número de puntos distinto (501, 502, 503…). `slam_toolbox` registra el sensor con el primer escaneo y descarta todos los que no coinciden.
2. Publica ángulos de 0 a 360°, pero `rf2o_laser_odometry` supone un escaneo centrado en el frente (−180 a +180°). Por eso confunde el frente con la parte de atrás y reporta el avance como retroceso.

[`scan_fixer/scan_fixer.py`](scan_fixer/scan_fixer.py) re-muestrea cada escaneo de `/scan_raw` a una rejilla fija de 500 puntos y publica:

| Tópico | Rejilla | Lo usa |
|---|---|---|
| `/scan_fixed` | 0 a 360° | `slam_toolbox`, AMCL y nuestro nodo de misión |
| `/scan_rf2o` | −180 a +180° | `rf2o_laser_odometry` |

```bash
python3 scan_fixer/scan_fixer.py --ros-args -p num_points:=500
```

### 1.9 Maniobras propias

- **Media vuelta en varios puntos:** como el Ackermann no gira sobre su eje, si el destino queda a más de 75° del frente, el robot hace tramos de avance y retroceso de 0.35 m antes de salir. Gira hacia el lado con más espacio.
- **Retroceso por bloqueo:** con la huella real del robot medida desde el LiDAR, detecta un obstáculo a menos de 8 cm de la defensa o la falta de avance. Retrocede 0.25 m si hay espacio atrás y vuelve a planear, hasta 3 veces.
- **Llegada por área:** una estación se da por alcanzada a menos de 0.30 m.

---

## 2. Instalación y uso

Requisitos: ROS 2 con Nav2, el workspace de Hiwonder del MentorPi (`navigation`, `slam`, `controller`) con **nuestros cambios aplicados** (ver [`mentorpi_ws/`](mentorpi_ws/)), [`scan_fixer`](scan_fixer/) corriendo, `paho-mqtt` y `PyYAML`.

> El workspace base del MentorPi es de **Hiwonder**, no de nuestra autoría, y no se incluye en este repo. En [`mentorpi_ws/`](mentorpi_ws/) están solo nuestros cambios (parches) y el mapa del laboratorio.

```bash
# 1. Copiar el paquete al workspace y compilar
cp -r robotica/shakey_logistica ~/ros2_ws/src/
pip install paho-mqtt
cd ~/ros2_ws && colcon build --packages-select shakey_logistica
source install/setup.bash

# 2. Configurar broker, usuario y contraseña en
#    shakey_logistica/config/estaciones.yaml  (sección mqtt)

# 3. Con la navegación corriendo y el robot sobre C1:
ros2 launch shakey_logistica mapa_planeo.launch.py mapa:=map_equipo2_lab_edit
ros2 launch shakey_logistica mision_mqtt.launch.py
```

Prueba rápida desde otra terminal:

```bash
mosquitto_pub -h <broker> -u <usuario> -P <contraseña> \
  -t shakey/real/amr/1/cmd/orden -m '{"order_id":"1","origin":"S1","destination":"D2"}'
mosquitto_sub -h <broker> -u <usuario> -P <contraseña> -t 'shakey/real/amr/1/mision/#' -v
```

## 3. Estructura

```
mentorpi_ws/                 # cambios al workspace de Hiwonder (parches) + mapas
scan_fixer/scan_fixer.py     # corrige el LiDAR LD19 para slam_toolbox y rf2o
shakey_logistica/
├── config/
│   ├── estaciones.yaml      # estaciones, MQTT, batería, maniobras (mision_mqtt)
│   └── logistica.yaml       # configuración de la prueba sin MQTT (logistica_auto)
├── launch/
│   ├── mision_mqtt.launch.py
│   ├── logistica_auto.launch.py
│   └── mapa_planeo.launch.py
├── shakey_logistica/
│   ├── mision_mqtt.py
│   ├── mision_core.py
│   ├── bateria.py
│   └── logistica_auto.py
├── package.xml
└── setup.py
```
