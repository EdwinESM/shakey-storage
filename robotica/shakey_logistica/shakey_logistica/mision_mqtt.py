#!/usr/bin/env python3
"""
mision_mqtt.py  -  Nodo del AMR: recibe ordenes de Node-RED por MQTT y las ejecuta con Nav2.

  * Logica de mision (protocolo, energia, carga, modo autonomo): mision_core.py (sin ROS, probada aparte)
  * Bateria (curva 6400-8200 mV, media movil de 100): bateria.py
  * Navegacion (Nav2, giro en varios puntos, retroceso con huella, llegada por area): copiada de
    logistica_auto.py sin cambios, salvo quitar su logica de bateria y cancelar la meta al abortar.

MQTT (prefijo = shakey/real/amr/1, ver protocolo_robot_nodered.md):
    entrada   <prefijo>/cmd/{orden,confirma,cancelar,modo,cargar,cargado,desconectado,stop,reanudar}
    salida    <prefijo>/mision/{estado (retenido), evento, alerta, estaciones (retenido)}

Uso (con navigation, scan_fixer y rf2o corriendo; el gateway puede seguir corriendo, usa otro client_id):
    ros2 launch shakey_logistica mision_mqtt.launch.py
    ros2 run shakey_logistica mision_mqtt --ros-args -p config:=/ruta/estaciones.yaml
"""
import json
import math
import os
import threading
import time

import yaml
from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.signals import SignalHandlerOptions
from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from std_srvs.srv import Empty
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import UInt16

import paho.mqtt.client as mqtt

from .mision_core import Mision

def largo_ruta(path):
    p = path.poses
    return sum(math.hypot(p[i].pose.position.x - p[i - 1].pose.position.x,
                          p[i].pose.position.y - p[i - 1].pose.position.y)
               for i in range(1, len(p)))


def yaw_de_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def ang_dif(a, b):
    """a - b normalizado a [-pi, pi]."""
    return math.atan2(math.sin(a - b), math.cos(a - b))


def yaw_inicial_ruta(path, adelante=0.40):
    """Direccion con la que arranca la ruta (hacia el punto a 'adelante' m del inicio)."""
    p = path.poses
    if len(p) < 2:
        return None
    a = p[0].pose.position
    for q in p[1:]:
        b = q.pose.position
        if math.hypot(b.x - a.x, b.y - a.y) >= adelante:
            return math.atan2(b.y - a.y, b.x - a.x)
    b = p[-1].pose.position
    return math.atan2(b.y - a.y, b.x - a.x)


def yaw_final_ruta(path, atras=0.30):
    p = path.poses
    if len(p) < 2:
        return None
    fin = p[-1].pose.position
    for k in range(len(p) - 2, -1, -1):
        q = p[k].pose.position
        if math.hypot(fin.x - q.x, fin.y - q.y) >= atras:
            return math.atan2(fin.y - q.y, fin.x - q.x)
    q = p[0].pose.position
    return math.atan2(fin.y - q.y, fin.x - q.x)



CODIGOS = {'S1': 1, 'S2': 2, 'D1': 3, 'D2': 4, 'C1': 5}      # mismos codigos que Plant / Insights


class NavAdaptador:
    """Interfaz de navegacion que espera mision_core (ver su docstring)."""
    def __init__(self, n):
        self.n = n

    def iniciar(self, nombre):
        self.n.iniciar(nombre)

    def estado(self):
        return self.n._nav_res

    def cancelar(self):
        self.n.cancelar()

    def odom_m(self):
        return self.n.odom_total

    def pose(self):
        return self.n.map_xy

    def largo(self, desde, hasta):
        return self.n.largo(desde, hasta)


class MisionMqtt(Node):
    def __init__(self):
        super().__init__('mision_mqtt')
        self.declare_parameter('config', os.path.join(get_package_share_directory('shakey_logistica'), 'config', 'estaciones.yaml'))
        with open(self.get_parameter('config').value) as f:
            c = yaml.safe_load(f)
        self.cfg = c
        self.est = {k.upper(): v for k, v in c['estaciones'].items()}
        self.cargador = c.get('cargador', 'C1').upper()
        self._fin = False                          # apagado del nodo
        self._cancel = threading.Event()           # cancelar la navegacion en curso
        self._nav_res = 'IDLE'                     # IDLE | ACTIVA | OK | FALLO  (lo lee mision_core)
        self.odom_total = 0.0
        self._odom_prev = None
        self._cache = {}                           # largos A* entre estaciones (el mapa es estatico)
        self.estado, self.destino = 'NAV', None

        # ---- parametros de navegacion (iguales a logistica_auto.py) ----
        n = c.get('navegacion', {})
        self.timeout_nav = n.get('timeout_s', 180)
        self.reintentos = n.get('reintentos', 2)
        r = c.get('retroceso', {})
        self.ret_on = r.get('activo', True)
        self.d_choque = r.get('dist_choque_m', 0.20)
        self.t_bloqueo = r.get('tiempo_bloqueo_s', 1.5)
        self.d_atras = r.get('dist_atras_libre_m', 0.25)
        self.d_ret = r.get('distancia_m', 0.25)
        self.v_ret = abs(r.get('velocidad_mps', 0.12))
        self.ang_frente = r.get('angulo_frente_rad', 0.0)
        self.cono = math.radians(r.get('cono_deg', 25))
        self.t_sin_avance = r.get('tiempo_sin_avance_s', 4.0)   # atorado si no avanza en este tiempo
        self.d_avance = r.get('avance_minimo_m', 0.05)
        self.odom_xy = None
        self.odom_yaw = None
        self.map_yaw = None
        self.map_xy = None
        self.r_llegada = c.get('navegacion', {}).get('radio_llegada_m', 0.30)
        g = c.get('giro', {})
        self.giro_on = g.get('activo', True)
        self.giro_umbral = math.radians(g.get('umbral_deg', 75))     # desde aqui hace la maniobra
        self.giro_ok = math.radians(g.get('tolerancia_deg', 30))     # termina al quedar dentro de esto
        self.giro_v = abs(g.get('velocidad_mps', 0.12))
        self.giro_r = g.get('radio_giro_m', 0.30)                    # >= radio minimo (~0.26 m)
        self.giro_tramo = g.get('largo_tramo_m', 0.35)
        self.giro_libre = g.get('dist_libre_m', 0.25)
        h = c.get('huella', {})
        self.h_frente = h.get('frente_m', 0.12)      # del centro del LiDAR a la defensa delantera
        self.h_atras = h.get('atras_m', 0.15)        # del centro del LiDAR a la defensa trasera
        self.h_ancho = h.get('medio_ancho_m', 0.10)  # del centro del LiDAR a cada costado
        self.h_margen = h.get('margen_m', 0.10)      # holgura minima entre la carroceria y un obstaculo
        self.h_propio = h.get('ignorar_radio_m', 0.13)  # lecturas mas cerca que esto del LiDAR son el propio robot (antena)
        self.giro_max = g.get('max_tramos', 8)
        self.giro_espacio_min = g.get('espacio_lado_min_m', 0.60)   # espacio lateral minimo para girar hacia el lado natural
        self.fallos_seguidos = 0

        self.scan = None
        self.goal = None
        qos_amcl = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(UInt16, c.get('topico_bateria', '/ros_robot_controller/battery'),
                                 lambda m: self.core.on_bateria(m.data), 10)
        self.create_subscription(LaserScan, c.get('topico_scan', '/scan_fixed'),
                                 lambda m: setattr(self, 'scan', m), qos_profile_sensor_data)
        self.create_subscription(Odometry, c.get('topico_odom', '/odom'), self.cb_odom, qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.cb_amcl, qos_amcl)
        self.pub_cmd = self.create_publisher(Twist, c.get('topico_cmd', '/controller/cmd_vel'), 10)
        self.pub_ini = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.ac_plan = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')
        self.ac_nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.cli_nomotion = self.create_client(Empty, 'request_nomotion_update')
        self.cli_limpiar = [self.create_client(ClearEntireCostmap, n) for n in
                            ('global_costmap/clear_entirely_global_costmap',
                             'local_costmap/clear_entirely_local_costmap')]
        self.cli_cancel = self.create_client(CancelGoal, 'navigate_to_pose/_action/cancel_goal')

        # ---- MQTT ----
        m = c['mqtt']
        self.pref = m['prefijo'].rstrip('/')
        cid = m.get('client_id', 'mision_amr1')
        try:
            self.mq = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=cid)
        except AttributeError:  # paho 1.x
            self.mq = mqtt.Client(client_id=cid)
        if m.get('usuario'):
            self.mq.username_pw_set(m['usuario'], str(m.get('password', '')))
        self.mq.will_set(f'{self.pref}/mision/estado', json.dumps({'online': False, 'estado': 'OFFLINE'}), qos=1, retain=True)
        self.mq.on_connect = self.on_connect
        self.mq.on_message = self.on_message
        self.mq.reconnect_delay_set(1, 10)

        # ---- logica de mision ----
        self.core = Mision(c, NavAdaptador(self), self.publicar, log=self.log)
        self.mq.connect_async(m['host'], int(m.get('puerto', 1883)), keepalive=30)
        self.mq.loop_start()
        # ancla: pose donde el robot quedo estacionado (cargando, esperando confirmacion, libre).
        # Mientras no navega, se re-publica en /initialpose para que la deriva de la IMU/rf2o no lo "mueva" en el mapa.
        an = c.get('ancla', {})
        self.ancla_on = an.get('activo', True)
        self.ancla_periodo = float(an.get('periodo_s', 15.0))
        self.ancla = None                              # (x, y, yaw) en "map"
        self._pausado = False                          # cmd/stop: robot detenido
        self.stop_ancla = bool(an.get('durante_stop', True))
        self.cov_max_reanudar = float(an.get('cov_max_reanudar', 0.05))   # m^2: arriba de esto no reanuda (LOC_DUDOSA)  # True: el ancla lo mantiene en su lugar mientras esta en STOP
        self._ancla_lock = threading.Lock()
        threading.Thread(target=self._bucle_ancla, daemon=True).start()
        threading.Thread(target=self._arranque, daemon=True).start()
        self.get_logger().info(f'Estaciones: {list(self.est)}  cargador: {self.cargador}  prefijo: {self.pref}')

    # ---------------- utilidades ----------------
    def log(self, txt):
        self.get_logger().info(str(txt))

    def cb_odom(self, m):
        self.odom_xy = (m.pose.pose.position.x, m.pose.pose.position.y)
        self.odom_yaw = yaw_de_quat(m.pose.pose.orientation)
        if self._odom_prev is not None:
            d = math.hypot(self.odom_xy[0] - self._odom_prev[0], self.odom_xy[1] - self._odom_prev[1])
            if d < 1.0:                              # un salto grande no es movimiento
                self.odom_total += d
        self._odom_prev = self.odom_xy

    # ---------------- MQTT ----------------
    def publicar(self, sub, d, qos=1, retain=False):
        try:
            self.mq.publish(f'{self.pref}/{sub}', json.dumps(d), qos=qos, retain=retain)
        except Exception as e:
            self.get_logger().warn(f'MQTT publicar fallo: {e}')

    def on_connect(self, client, userdata, flags, rc, *args):
        client.subscribe(f'{self.pref}/cmd/#', qos=1)
        tabla = {k: {'x': float(v['x']), 'y': float(v['y']), 'code': CODIGOS.get(k, 0)} for k, v in self.est.items()}
        self.publicar('mision/estaciones', tabla, 1, True)
        self.get_logger().info(f'MQTT conectado, escuchando {self.pref}/cmd/#')
        if hasattr(self, 'core'):
            self.core.on_cmd('_conectado', {})       # fuerza publicar el estado

    def on_message(self, client, userdata, msg):
        try:
            sub = msg.topic[len(self.pref) + len('/cmd/'):]
            txt = msg.payload.decode(errors='ignore').strip()
            p = json.loads(txt) if txt else {}
        except Exception as e:
            self.get_logger().warn(f'mensaje MQTT ilegible en {msg.topic}: {e}')
            return
        self.get_logger().info(f'MQTT <- {sub} {p}')
        if sub in ('stop', 'parar'):
            self._pausado = True
            if not self.stop_ancla:                   # solo si se piensa mover a mano: soltar el ancla
                with self._ancla_lock:
                    self.ancla = None
            threading.Thread(target=self._frenar, daemon=True).start()   # cero a 20 Hz durante 1 s
        if sub in ('reanudar', 'continuar') and self._pausado:
            threading.Thread(target=self._al_reanudar, args=(sub, p), daemon=True).start()
            return                                    # el nucleo se entera despues de verificar la localizacion
        try:
            self.core.on_cmd(sub, p)
        except Exception as e:
            self.get_logger().error(f'error atendiendo {sub}: {e}')

    def _frenar(self):
        t_fin = time.time() + 1.0
        while time.time() < t_fin:
            self.pub_cmd.publish(Twist())
            time.sleep(0.05)

    def _al_reanudar(self, sub, p):
        """REANUDAR: fija la pose indicada (si la hay), relocaliza sin moverse y solo si AMCL queda
        seguro deja que el nucleo retome la orden. Si no, sigue DETENIDO y avisa LOC_DUDOSA."""
        try:
            if 'x' in p and 'y' in p:
                self._publicar_pose(float(p['x']), float(p['y']), float(p.get('yaw', 0.0)), 0.05, 0.05)
                self.log(f"pose fijada a mano en ({p['x']}, {p['y']})")
            elif isinstance(p.get('estacion'), str) and p['estacion'].upper() in self.est:
                e = self.est[p['estacion'].upper()]
                self._publicar_pose(float(e['x']), float(e['y']), float(e.get('yaw', 0.0)), 0.05, 0.05)
                self.log(f"pose fijada en {p['estacion'].upper()}")
            time.sleep(0.5)
            self.relocalizar(veces=4)
            time.sleep(0.5)
            cov = getattr(self, 'cov_xy', None)
            if cov is not None and cov > self.cov_max_reanudar:
                self.log(f'localizacion dudosa al reanudar (cov_xy {cov:.3f}): sigo DETENIDO')
                self.core.on_cmd('_loc_dudosa', {'cov_xy': round(cov, 4)})
                return                                # sigue pausado; el operador decide
            self._pausado = False
            self.core.on_cmd(sub, p)
        except Exception as e:
            self.get_logger().error(f'error al reanudar: {e}')

    # ---------------- interfaz de navegacion para mision_core ----------------
    def iniciar(self, nombre):
        with self._ancla_lock:
            self.ancla = None                          # va a moverse: se suelta el ancla
        self._cancel.clear()
        self._nav_res = 'ACTIVA'
        threading.Thread(target=self._run_nav, args=(nombre,), daemon=True).start()

    def _run_nav(self, nombre):
        try:
            r = self.ir(nombre)
        except Exception as e:
            self.get_logger().error(f'error navegando a {nombre}: {e}')
            r = 'FALLO'
        self._nav_res = 'IDLE' if self._cancel.is_set() else r
        self._fijar_ancla()                            # quedo detenido (llego, fallo o se cancelo)

    def cancelar(self):
        self._cancel.set()
        g = self.goal
        if g is not None:
            try:
                g.cancel_goal_async()
            except Exception:
                pass
        self.pub_cmd.publish(Twist())

    def largo(self, desde, hasta):
        """Largo A* (m) entre estaciones; desde=None usa la pose actual del robot. None si no hay ruta."""
        if desde is not None and desde == hasta:
            return 0.0
        k = (desde, hasta)
        if desde is not None and k in self._cache:
            return self._cache[k]
        r = self.ruta(hasta, desde=desde)
        if r is None:
            return None
        L = largo_ruta(r)
        if desde is not None:
            self._cache[k] = L
        return L

    def _publicar_pose(self, x, y, yaw, cov_xy=0.02, cov_yaw=0.02):
        m = PoseWithCovarianceStamped()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.pose.pose.position.x, m.pose.pose.position.y = float(x), float(y)
        m.pose.pose.orientation.z = math.sin(yaw / 2)
        m.pose.pose.orientation.w = math.cos(yaw / 2)
        cov = [0.0] * 36
        cov[0] = cov[7] = cov_xy
        cov[35] = cov_yaw
        m.pose.covariance = cov
        self.pub_ini.publish(m)

    def _fijar_ancla(self):
        """Guarda la pose actual de AMCL como el lugar donde el robot esta estacionado."""
        if not self.ancla_on or (self._pausado and not self.stop_ancla):
            return
        time.sleep(1.0)                                # deja que AMCL termine de actualizar
        if self.map_xy is not None and self.map_yaw is not None:
            with self._ancla_lock:
                self.ancla = (self.map_xy[0], self.map_xy[1], self.map_yaw)
            self.log(f'ancla fijada en ({self.ancla[0]:.2f}, {self.ancla[1]:.2f})')

    def _bucle_ancla(self):
        """Mientras el robot no navega, mantiene su pose en el ancla y limpia los bordes fantasma."""
        while not self._fin:
            time.sleep(self.ancla_periodo)
            if not self.ancla_on or self._nav_res == 'ACTIVA' or (self._pausado and not self.stop_ancla):
                continue
            with self._ancla_lock:
                a = self.ancla
            if a is None:
                continue
            for _ in range(2):
                if self._nav_res == 'ACTIVA' or self.ancla is None:     # empezo a moverse: no pisar a AMCL con una pose vieja
                    break
                self._publicar_pose(*a)
                time.sleep(0.3)
            self.limpiar_costmaps()

    def _arranque(self):
        """Pose inicial en el cargador y precalculo de los largos entre estaciones."""
        time.sleep(3.0)
        if self.cfg.get('pose_inicial_en_cargador', True):
            e = self.est[self.cargador]
            m = PoseWithCovarianceStamped()
            m.header.frame_id = 'map'
            m.pose.pose.position.x = float(e['x'])
            m.pose.pose.position.y = float(e['y'])
            m.pose.pose.orientation.z = math.sin(float(e.get('yaw', 0.0)) / 2)
            m.pose.pose.orientation.w = math.cos(float(e.get('yaw', 0.0)) / 2)
            cov = [0.0] * 36
            cov[0] = cov[7] = 0.05
            cov[35] = 0.05
            m.pose.covariance = cov
            for _ in range(3):
                m.header.stamp = self.get_clock().now().to_msg()
                self.pub_ini.publish(m)
                time.sleep(0.3)
            self.log(f'pose inicial fijada en {self.cargador}')
            with self._ancla_lock:
                self.ancla = (float(e['x']), float(e['y']), float(e.get('yaw', 0.0)))
        threading.Thread(target=self._bucle_core, daemon=True).start()
        for _ in range(6):                               # precalculo (reintenta si Nav2 aun no esta listo)
            fallo = False
            for a in self.est:
                for b in self.est:
                    if a != b and (a, b) not in self._cache and self.largo(a, b) is None:
                        fallo = True
            if not fallo:
                self.log('largos A* entre estaciones precalculados')
                break
            time.sleep(5.0)

    def _bucle_core(self):
        while rclpy.ok() and not self._fin:
            try:
                self.core.tick()
            except Exception as e:
                self.get_logger().error(f'error en tick: {e}')
            time.sleep(0.5)

    # ---------------- el resto: navegacion (copiada de logistica_auto.py) ----------------
    @property
    def detener(self):
        return self._fin or self._cancel.is_set()

    @detener.setter
    def detener(self, v):
        self._fin = bool(v)

    def cb_amcl(self, m):
        p = m.pose.pose
        self.map_xy = (p.position.x, p.position.y)
        self.map_yaw = yaw_de_quat(p.orientation)
        self.cov_xy = max(m.pose.covariance[0], m.pose.covariance[7])

    def dist_a(self, nombre):
        """Distancia (m) de la pose de AMCL a la estacion, o inf si no hay pose."""
        if self.map_xy is None:
            return float('inf')
        e = self.est[nombre]
        return math.hypot(self.map_xy[0] - float(e['x']), self.map_xy[1] - float(e['y']))


    def pose(self, nombre, yaw=None):
        e = self.est[nombre]
        ps = PoseStamped()
        ps.header.frame_id = 'map'
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x, ps.pose.position.y = float(e['x']), float(e['y'])
        yaw = float(e.get('yaw', 0.0)) if yaw is None else yaw
        ps.pose.orientation.z, ps.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return ps

    @staticmethod
    def esperar(fut, timeout):
        t0 = time.time()
        while not fut.done():
            if time.time() - t0 > timeout:
                return False
            time.sleep(0.02)
        return True

    def ruta(self, destino, desde=None):
        """Ruta A* (nav_msgs/Path) desde la pose actual o desde otra estacion."""
        if not self.ac_plan.wait_for_server(timeout_sec=5.0):
            return None
        g = ComputePathToPose.Goal()
        g.goal, g.planner_id = self.pose(destino), 'GridBased'
        if desde is not None:
            g.start, g.use_start = self.pose(desde), True
        f = self.ac_plan.send_goal_async(g)
        if not self.esperar(f, 5.0) or not f.result().accepted:
            return None
        fr = f.result().get_result_async()
        if not self.esperar(fr, 10.0) or fr.result().status != GoalStatus.STATUS_SUCCEEDED:
            return None
        p = fr.result().result.path
        return p if len(p.poses) >= 2 else None

    # ---------------- obstaculos ----------------
    def dist_sector(self, centro):
        s = self.scan
        if s is None:
            return float('inf')
        d = float('inf')
        for i, r in enumerate(s.ranges):
            if s.range_min < r < s.range_max and r > self.h_propio:
                a = s.angle_min + i * s.angle_increment - centro
                if abs(math.atan2(math.sin(a), math.cos(a))) <= self.cono:
                    d = min(d, r)
        return d

    def holgura(self, sentido, girando=True):
        """Distancia minima (m) entre la carroceria y un obstaculo, mirando hacia donde se mueve.
        sentido = +1 adelante, -1 atras. Incluye los costados del lado que avanza (las esquinas
        barren hacia el lado al girar). Ignora puntos dentro de la huella (antena, cables)."""
        s = self.scan
        if s is None:
            return float('inf')
        f, a, w = self.h_frente, self.h_atras, self.h_ancho
        dmin = float('inf')
        for i, r in enumerate(s.ranges):
            if not (s.range_min < r < s.range_max) or r > 1.5 or r <= self.h_propio:
                continue
            ang = s.angle_min + i * s.angle_increment - self.ang_frente
            x, y = r * math.cos(ang), r * math.sin(ang)
            if -a <= x <= f and abs(y) <= w:
                continue                              # golpe del propio robot
            if not girando:
                # en linea recta solo estorba lo que queda en el carril que va a barrer
                if abs(y) > w + self.h_margen:
                    continue
                if sentido > 0 and x > f:
                    dmin = min(dmin, x - f)
                elif sentido < 0 and x < -a:
                    dmin = min(dmin, -a - x)
                continue
            # girando, el coche barre de lado en TODO su largo: al retroceder con la direccion
            # torcida la nariz se abre hacia el costado. Solo se ignora lo que queda justo
            # delante (si va hacia atras) o justo detras (si va hacia adelante), en su carril.
            if sentido > 0 and x < -a and abs(y) <= w:
                continue
            if sentido < 0 and x > f and abs(y) <= w:
                continue
            dx = max(-a - x, 0.0, x - f)
            dy = max(abs(y) - w, 0.0)
            dmin = min(dmin, math.hypot(dx, dy))
        return dmin

    def despegar(self):
        """Pegado atras: avanza recto un poco para separarse antes de replanear."""
        if self.holgura(+1, girando=False) < self.h_margen + 0.10:
            return False
        tw = Twist()
        tw.linear.x = self.v_ret
        t_fin = time.time() + 0.20 / self.v_ret
        while time.time() < t_fin and not self.detener and self.holgura(+1, girando=False) >= self.h_margen:
            self.pub_cmd.publish(tw)
            time.sleep(0.05)
        self.pub_cmd.publish(Twist())
        time.sleep(0.5)
        return True

    def retroceder(self, motivo=''):
        frente = self.dist_sector(self.ang_frente)
        atras = self.dist_sector(self.ang_frente + math.pi)
        if self.holgura(-1, girando=False) < self.h_margen + 0.05:
            if self.despegar():
                self.log(f'{motivo}: pegado atras, avance recto para separarme (frente {frente:.2f} m)')
                return True
            self.log(f'{motivo}: sin espacio atras ni adelante (frente {frente:.2f} m, atras {atras:.2f} m)')
            return False
        self.log(f'{motivo}: retrocediendo (frente {frente:.2f} m, atras {atras:.2f} m)')
        time.sleep(0.6)
        tw = Twist()
        tw.linear.x = -self.v_ret
        t_fin = time.time() + self.d_ret / self.v_ret
        while time.time() < t_fin and not self.detener and self.holgura(-1, girando=False) >= self.h_margen:
            self.pub_cmd.publish(tw)
            time.sleep(0.05)
        self.pub_cmd.publish(Twist())
        time.sleep(0.5)
        return True

    # ---------------- media vuelta (giro en tres puntos) ----------------
    def mover_tramo(self, v, w, largo, yaw_meta_odom):
        """Avanza (v>0) o retrocede (v<0) con giro w hasta 'largo' m, obstaculo o rumbo alcanzado."""
        sentido = 1 if v > 0 else -1
        tw = Twist()
        tw.linear.x, tw.angular.z = v, w
        t_fin = time.time() + largo / abs(v)
        while time.time() < t_fin and not self.detener:
            if self.holgura(sentido) < self.h_margen:
                break
            if self.odom_yaw is not None and abs(ang_dif(yaw_meta_odom, self.odom_yaw)) < self.giro_ok:
                break
            self.pub_cmd.publish(tw)
            time.sleep(0.05)
        self.pub_cmd.publish(Twist())
        time.sleep(0.4)

    def media_vuelta(self, yaw_deseado_map):
        """Giro en varios puntos (adelante/atras con direccion contraria) hasta apuntar a yaw_deseado."""
        if self.map_yaw is None or self.odom_yaw is None:
            return
        delta = ang_dif(yaw_deseado_map, self.map_yaw)
        if abs(delta) < self.giro_umbral:
            return
        # nariz pegada a algo: primero retroceder recto, y DESPUES decidir hacia que lado girar
        if self.holgura(+1) < self.h_margen + 0.15 and self.holgura(-1, girando=False) > 0.30:
            self.log('poco espacio al frente: retrocedo recto antes de girar')
            tw = Twist()
            tw.linear.x = -self.giro_v
            t_fin = time.time() + 0.30 / self.giro_v
            while time.time() < t_fin and not self.detener and \
                    self.holgura(-1, girando=False) >= self.h_margen:
                self.pub_cmd.publish(tw)
                time.sleep(0.05)
            self.pub_cmd.publish(Twist())
            time.sleep(0.6)                           # deja que AMCL actualice el rumbo
            delta = ang_dif(yaw_deseado_map, self.map_yaw)
        # el giro se mide con la odometria (continua), relativo al rumbo actual
        yaw_meta = self.odom_yaw + delta
        sentido = 1.0 if delta > 0 else -1.0
        # lado del giro: el NATURAL (hacia donde esta la ruta). Solo se cambia al otro lado si el natural
        # no tiene espacio para la maniobra y el otro tiene mas; o si la vuelta es casi de 180 grados
        # (ahi da igual el lado) y el otro lado esta mas libre.
        izq = self.dist_sector(self.ang_frente + math.pi / 2)
        der = self.dist_sector(self.ang_frente - math.pi / 2)
        natural, otro = (izq, der) if sentido > 0 else (der, izq)
        cambiar = (natural < self.giro_espacio_min and otro > natural) or \
                  (abs(delta) > math.radians(160) and otro > natural + 0.30)
        if cambiar:
            sentido = -sentido
            delta = delta - 2 * math.pi if delta > 0 else delta + 2 * math.pi
            yaw_meta = self.odom_yaw + delta
        self.log(f'espacio izq {izq:.2f} m, der {der:.2f} m: giro hacia la '
                 f'{"izquierda" if sentido > 0 else "derecha"}{" (cambio de lado por espacio)" if cambiar else ""}')
        w = sentido * self.giro_v / self.giro_r
        self.log(f'media vuelta: faltan {math.degrees(delta):.0f} grados')
        self.estado_previo, self.estado = self.estado, 'MANIOBRANDO'
        inicio = 1 if self.holgura(+1) < self.h_margen + 0.05 else 0   # 1 = empieza en reversa
        for i in range(inicio, inicio + self.giro_max):
            restante = ang_dif(yaw_meta, self.odom_yaw)
            if abs(restante) < self.giro_ok or self.detener:
                break
            if i % 2 == 0:      # adelante girando: si hay espacio sigue el arco completo sin maniobrar
                largo = max(self.giro_tramo, abs(restante) * self.giro_r + 0.05)
                self.mover_tramo(self.giro_v, w, largo, yaw_meta)
            else:               # atras con la direccion al reves: sigue girando en el mismo sentido
                self.mover_tramo(-self.giro_v, w, self.giro_tramo, yaw_meta)
        self.estado = self.estado_previo
        self.log(f'maniobra terminada: quedan {math.degrees(ang_dif(yaw_meta, self.odom_yaw)):.0f} grados')

    def relocalizar(self, veces=2):
        """Pide a AMCL que corrija la pose con el LiDAR sin que el robot se mueva.
        Quita la deriva acumulada mientras estuvo quieto (cargando, recogiendo, entregando)."""
        if not self.cli_nomotion.wait_for_service(timeout_sec=1.0):
            return
        for _ in range(veces):
            self.esperar(self.cli_nomotion.call_async(Empty.Request()), 1.0)
            time.sleep(0.4)

    def limpiar_costmaps(self):
        """Borra obstaculos 'fantasma' que quedaron marcados (p. ej. tras un salto de localizacion)."""
        for cli in self.cli_limpiar:
            if cli.wait_for_service(timeout_sec=1.0):
                self.esperar(cli.call_async(ClearEntireCostmap.Request()), 2.0)
        time.sleep(1.0)                            # deja que se vuelvan a llenar con el LiDAR actual

    # ---------------- navegacion ----------------
    # ---------------- navegacion ----------------
    def ir(self, nombre):
        """Navega a 'nombre' (bloquea). Devuelve 'OK' o 'FALLO'. Lo llama _run_nav en un hilo."""
        self.destino = nombre
        retrocesos, intento = 0, 0
        if self.dist_a(nombre) <= self.r_llegada:
            return 'OK'
        self.relocalizar()                            # corrige deriva de estar quieto antes de salir
        while intento <= self.reintentos and not self.detener:
            self.limpiar_costmaps()                   # siempre: quita bordes fantasma antes de planear
            r = self.ruta(nombre)
            if r is not None and self.giro_on:
                y0 = yaw_inicial_ruta(r)
                if y0 is not None:
                    self.media_vuelta(y0)
                    self.limpiar_costmaps()
                    r = self.ruta(nombre) or r            # replanear desde la nueva orientacion
            yaw = yaw_final_ruta(r) if r is not None else None
            if not self.ac_nav.wait_for_server(timeout_sec=5.0):
                self.log('bt_navigator no disponible')
                return 'FALLO'
            g = NavigateToPose.Goal()
            g.pose = self.pose(nombre, yaw)
            f = self.ac_nav.send_goal_async(g)
            if not self.esperar(f, 5.0) or not f.result().accepted:
                intento += 1
                continue
            self.goal = f.result()
            fr = self.goal.get_result_async()
            t0, t_cerca, motivo = time.time(), None, None
            ref_xy, t_ref = self.odom_xy, time.time()
            while not fr.done():
                if self.detener:                      # cancelado desde la mision: cancela tambien la meta de Nav2
                    self.goal.cancel_goal_async()
                    self.pub_cmd.publish(Twist())
                    self.goal = None
                    return 'FALLO'
                # llegada por area: dentro del radio ya cuenta, no hace falta el punto exacto
                if self.dist_a(nombre) <= self.r_llegada:
                    self.goal.cancel_goal_async()
                    self.esperar(fr, 3.0)
                    self.goal = None
                    self.pub_cmd.publish(Twist())
                    self.log(f'llego al area de {nombre} ({self.dist_a(nombre):.2f} m del punto)')
                    return 'OK'
                # atorado: Nav2 sigue activo pero el robot no se mueve (choque con algo que el LiDAR no ve)
                xy = self.odom_xy
                if xy is not None and ref_xy is not None:
                    if math.hypot(xy[0] - ref_xy[0], xy[1] - ref_xy[1]) > self.d_avance:
                        ref_xy, t_ref = xy, time.time()
                    elif self.ret_on and time.time() - t_ref > self.t_sin_avance:
                        motivo = 'sin avance'
                        break
                elif ref_xy is None:
                    ref_xy = xy
                if time.time() - t0 > self.timeout_nav:
                    motivo = 'timeout'
                    break
                if self.ret_on and self.holgura(+1, girando=False) < self.d_choque:
                    t_cerca = t_cerca or time.time()
                    if time.time() - t_cerca >= self.t_bloqueo:
                        motivo = 'bloqueo'
                        break
                else:
                    t_cerca = None
                time.sleep(0.05)
            if fr.done() and (fr.result().status == GoalStatus.STATUS_SUCCEEDED or
                              self.dist_a(nombre) <= self.r_llegada):
                self.goal = None
                return 'OK'
            if not fr.done():
                self.goal.cancel_goal_async()
                self.esperar(fr, 3.0)
            self.goal = None
            # cualquier falla (choque, sin avance, Nav2 aborto) -> retroceder y replanear
            if self.ret_on and retrocesos < 3:
                retrocesos += 1
                if self.retroceder(motivo or 'Nav2 aborto'):
                    self.log(f'replaneando hacia {nombre} ({retrocesos}/3)')
                    continue
            intento += 1
            self.log(f'fallo hacia {nombre} ({motivo or "abortado"}), reintento {intento}')
            time.sleep(2.0)
        return 'FALLO'


def main():
    # Sin el manejador de senales de rclpy: Ctrl+C llega como KeyboardInterrupt y ROS sigue vivo
    # lo suficiente para cancelar la meta en Nav2 y detener el robot antes de cerrar.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    nodo = MisionMqtt()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(nodo)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        nodo._fin = True
        nodo.get_logger().info('Deteniendo: cancelando todas las metas de Nav2')
        try:
            nodo.publicar('mision/estado', {'online': False, 'estado': 'OFFLINE'}, 1, True)
        except Exception:
            pass
        if nodo.cli_cancel.wait_for_service(timeout_sec=2.0):
            fut = nodo.cli_cancel.call_async(CancelGoal.Request())
            t0 = time.time()
            while not fut.done() and time.time() - t0 < 3.0:
                ex.spin_once(timeout_sec=0.1)
        t0 = time.time()
        while time.time() - t0 < 1.0:
            nodo.pub_cmd.publish(Twist())
            time.sleep(0.05)
        nodo.mq.loop_stop()
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
