# Shakey Storage — Almacén inteligente

Proyecto integrador de la concentración en **Sistemas Ciberfísicos**, del Tecnológico de Monterrey, Campus Ciudad de México.

**Shakey Storage** es un almacén inteligente a escala. Un robot móvil autónomo (AMR) traslada material entre estaciones de recogida y de entrega. La estación de carga se alimenta con una celda fotovoltaica emulada, y la operación se supervisa desde un SCADA conectado a la nube.

---

## Equipo

| Integrante | Matrícula | Módulos |
|---|---|---|
| Leonardo Agapito Sánchez | A01666579 | Manufactura y simulación · Nube y SCADA |
| Edwin Emmanuel Salazar Meza | A01738380 | Robótica · Comunicaciones |
| Jorge Ángel García Aparicio | A01665421 | Redes eléctricas |
| Pablo Andrés Rímola Blanco | A01665254 | Inteligencia artificial |

## Arquitectura general

```mermaid
flowchart LR
    subgraph Almacén
        AMR[AMR MentorPi A1<br/>ROS 2 + Nav2]
        CARGA[Estación de carga<br/>celda FV emulada + ESP32]
    end
    BROKER[(Broker MQTT<br/>Mosquitto)]
    SCADA[SCADA<br/>Node-RED / Optix]
    NUBE[Nube<br/>Insights Hub / AWS]
    IA[Inteligencia artificial]

    AMR -- "estado, eventos, alertas" --> BROKER
    BROKER -- "órdenes" --> AMR
    CARGA -- "telemetría" --> BROKER
    BROKER <-- "WebSocket" --> SCADA
    BROKER --> NUBE
    NUBE --> IA
```

- **AMR ↔ AMR:** tópicos de ROS 2 (DDS), sin broker.
- **AMR y ESP32 → sistema:** MQTT.
- **SCADA:** se conecta al mismo broker MQTT por WebSocket.

## Módulos

| Módulo | Carpeta | Responsable | Estado |
|---|---|---|---|
| Robótica (AMR) | [`robotica/`](robotica/) | Edwin | ✅ Listo |
| Comunicaciones | [`comunicaciones/`](comunicaciones/) | Edwin y equipo | 🚧 Pendiente |
| Redes eléctricas | [`redes_electricas/`](redes_electricas/) | Jorge | 🚧 Pendiente |
| Manufactura y simulación | [`manufactura_simulacion/`](manufactura_simulacion/) | Leonardo | 🚧 Pendiente |
| Nube y SCADA | [`nube_scada/`](nube_scada/) | Leonardo | 🚧 Pendiente |
| Inteligencia artificial | [`inteligencia_artificial/`](inteligencia_artificial/) | Pablo | 🚧 Pendiente |
| Administración de proyectos | [`administracion_proyectos/`](administracion_proyectos/) | Todo el equipo | 🚧 Pendiente |
| Integración del sistema | Esta página | Todo el equipo | 🚧 Pendiente |

### Robótica (AMR) — resumen

Paquete de ROS 2 `shakey_logistica` para el Hiwonder MentorPi A1:

- Recibe órdenes por MQTT (*recoger en S1/S2, entregar en D1/D2*) y navega con Nav2, usando A* sobre un mapa editado.
- Antes de aceptar una orden decide si le alcanza la batería y, si no, va primero al cargador C1.
- Tiene paro y reanudación remotos, media vuelta en varios puntos (dirección Ackermann) y retroceso ante bloqueos.

➡️ Documentación completa en [`robotica/README.md`](robotica/README.md).

## Integración del sistema

> 🚧 **Pendiente.** Aquí se describirá la prueba de punta a punta: orden desde el SCADA → AMR → confirmación en estación → datos en la nube.

- [ ] Flujo completo de una orden, con capturas del SCADA
- [ ] Tabla de tópicos MQTT compartidos entre módulos
- [ ] Video o evidencia de la demostración final
- [ ] Resultados y conclusiones generales

## Estructura del repositorio

```
shakey-storage/
├── robotica/                  # AMR: paquete ROS 2 shakey_logistica
├── comunicaciones/
├── redes_electricas/
├── manufactura_simulacion/
├── nube_scada/
├── inteligencia_artificial/
├── administracion_proyectos/
├── CONTRIBUTING.md
└── README.md
```

## Cómo colaborar

Lee [CONTRIBUTING.md](CONTRIBUTING.md). En resumen: cada quien trabaja en la carpeta de su módulo y en su propia rama, y abre un Pull Request hacia `main`.

## Licencia

[MIT](LICENSE)
