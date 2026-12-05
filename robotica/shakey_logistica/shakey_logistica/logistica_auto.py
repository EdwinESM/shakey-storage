#!/usr/bin/env python3
"""
logistica_auto.py  -  Ciclo autonomo de logistica para el MentorPi (prueba, sin MQTT).

Estaciones:
  C1          cargador de bateria (origen del mapa, ahi arranca el robot)
  S3, S4      estaciones de RECOGIDA (carga de material)
  S1, S2      estaciones de ENTREGA (descarga de material)

Ciclo: C1 -> recoger (S3/S4) -> entregar (S1/S2) -> siguiente tarea ... y vuelve a C1 cuando
la bateria no alcanza.

Decision de energia (antes de cada tarea, con el robot detenido):
  L = ruta(actual -> recogida) + ruta(recogida -> entrega) + ruta(entrega -> C1)   [A* de Nav2]
  V_final = V_ahora - k * L          (k = volts que baja la bateria por metro)
  si V_final >= v_reserva  -> hace la tarea
  si no                    -> va a C1 y espera a que V >= v_salida
  Ademas, si en marcha la bateria cae debajo de v_minimo, aborta y va a cargar.
  k se ajusta solo (promedio movil) midiendo el voltaje antes y despues de cada tramo.

Uso (con navigation, scan_fixer y rf2o corriendo y el robot localizado sobre C1):
  cd ~/shared && python3 logistica_auto.py --ros-args -p config:=/home/ubuntu/shared/logistica.yaml
Estado en el topico /logistica/estado (std_msgs/String, JSON):
  ros2 topic echo /logistica/estado
"""
import json
import math
import os
import statistics
import threading
import time
from collections import deque

import yaml
from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy, DurabilityPolicy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from std_srvs.srv import Empty
from nav_msgs.msg import Odometry
from action_msgs.srv import CancelGoal
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String, UInt16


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


class LogisticaAuto(Node):
    def __init__(self):
        super().__init__('logistica_auto')
        self.declare_parameter('config', os.path.join(get_package_share_directory('shakey_logistica'), 'config', 'logistica.yaml'))
        with open(self.get_parameter('config').value) as f:
            c = yaml.safe_load(f)
        self.est = {k.upper(): v for k, v in c['estaciones'].items()}
        self.cargador = c.get('cargador', 'C1').upper()
        self.tareas = [(a.upper(), b.upper()) for a, b in c['tareas']]
        self.t_recoger = c.get('tiempo_recoger_s', 5)
        self.t_entregar = c.get('tiempo_entregar_s', 5)
        b = c['bateria']
        self.v_min = b['v_minimo']                  # 6.2 V: abortar y cargar
        self.v_res = b['v_reserva']                 # 7.0 V: debe sobrar al regresar a C1
        self.v_sal = b['v_salida']                  # voltaje para salir del cargador
        self.t_carga_max = b.get('carga_max_min', 60) * 60
        self.t_estable = b.get('estable_s', 10)
        self.k = b['v_por_metro']                   # V que baja por metro (se ajusta solo)
        self.k_auto = b.get('ajuste_automatico', True)
        self.v_manual = b.get('v_manual', -1.0)     # >= 0 para simular voltaje en pruebas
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

        self.mv = deque(maxlen=60)                  # ~ ultimos segundos de bateria (mV, con tiempo)
        self.scan = None
        self.goal = None
        self.detener = False
        self.estado, self.destino, self.tarea_i = 'INICIANDO', None, 0
        self.ultima = {}
        self.create_subscription(UInt16, c.get('topico_bateria', '/ros_robot_controller/battery'),
                                 lambda m: self.mv.append((time.time(), m.data)), 10)
        self.create_subscription(LaserScan, c.get('topico_scan', '/scan_fixed'),
                                 lambda m: setattr(self, 'scan', m), qos_profile_sensor_data)
        self.create_subscription(Odometry, c.get('topico_odom', '/odom'), self.cb_odom,
                                 qos_profile_sensor_data)
        qos_amcl = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose',
                                 self.cb_amcl,
                                 qos_amcl)
        self.pub_cmd = self.create_publisher(Twist, c.get('topico_cmd', '/controller/cmd_vel'), 10)
        self.pub_est = self.create_publisher(String, '/logistica/estado', 10)
        self.ac_plan = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')
        self.ac_nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.cli_nomotion = self.create_client(Empty, 'request_nomotion_update')
        self.cli_limpiar = [self.create_client(ClearEntireCostmap, n) for n in
                            ('global_costmap/clear_entirely_global_costmap',
                             'local_costmap/clear_entirely_local_costmap')]
        self.cli_cancel = self.create_client(CancelGoal, 'navigate_to_pose/_action/cancel_goal')
        self.create_timer(2.0, self.publicar)
        threading.Thread(target=self.ciclo, daemon=True).start()

    def cb_amcl(self, m):
        p = m.pose.pose
        self.map_xy = (p.position.x, p.position.y)
        self.map_yaw = yaw_de_quat(p.orientation)

    def dist_a(self, nombre):
        """Distancia (m) de la pose de AMCL a la estacion, o inf si no hay pose."""
        if self.map_xy is None:
            return float('inf')
        e = self.est[nombre]
        return math.hypot(self.map_xy[0] - float(e['x']), self.map_xy[1] - float(e['y']))

    def cb_odom(self, m):
        self.odom_xy = (m.pose.pose.position.x, m.pose.pose.position.y)
        self.odom_yaw = yaw_de_quat(m.pose.pose.orientation)

    # ---------------- bateria ----------------
    def volts(self, ventana=3.0):
        if self.v_manual >= 0:
            return self.v_manual
        ahora = time.time()
        datos = [mv for t, mv in self.mv if ahora - t <= ventana]
        return statistics.median(datos) / 1000.0 if datos else None

    def volts_detenido(self):
        """Voltaje en reposo: espera a que pase la caida por carga de motores."""
        time.sleep(1.5)
        return self.volts(2.0)

    # ---------------- utilidades ----------------
    def log(self, txt):
        self.get_logger().info(txt)
        self.ultima['evento'] = txt
        self.publicar()

    def publicar(self):
        v = self.volts()
        d = dict(self.ultima, t=round(time.time(), 1), estado=self.estado, destino=self.destino,
                 volts=None if v is None else round(v, 2), k_v_por_m=round(self.k, 4))
        self.pub_est.publish(String(data=json.dumps(d)))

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

    def largo(self, destino, desde=None):
        r = self.ruta(destino, desde)
        return None if r is None else largo_ruta(r)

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
    def ir(self, nombre, vigilar_bateria=True):
        """Navega a 'nombre'. Devuelve 'OK', 'FALLO' o 'BATERIA'."""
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
                if self.detener:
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
                v = self.volts(5.0)                 # ventana larga: filtra caidas por arranque
                if vigilar_bateria and v is not None and v < self.v_min:
                    motivo = 'bateria'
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
            if motivo == 'bateria':
                self.log(f'bateria bajo {self.v_min} V en camino a {nombre}')
                return 'BATERIA'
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

    def tramo(self, nombre):
        """Va a una estacion y actualiza k con el voltaje antes/despues."""
        v0 = self.volts_detenido()
        L = self.largo(nombre)
        res = self.ir(nombre)
        if res == 'OK' and self.v_manual >= 0 and L:     # simulacion: la bateria baja k*L
            self.v_manual = max(0.0, self.v_manual - self.k * L)
            return res
        if res == 'OK' and self.k_auto and v0 is not None and L and L > 1.0:
            v1 = self.volts_detenido()
            if v1 is not None and 0 < v0 - v1 < 1.0:
                k_med = (v0 - v1) / L
                self.k = 0.8 * self.k + 0.2 * k_med     # promedio movil
                self.ultima['k_medido'] = round(k_med, 4)
        return res

    # ---------------- carga ----------------
    def cargar(self):
        self.estado = 'YENDO_A_CARGAR'
        if self.ir(self.cargador, vigilar_bateria=False) != 'OK':
            self.log('no pude llegar al cargador')
            return False
        self.estado = 'CARGANDO'
        self.log(f'cargando hasta {self.v_sal} V (estable {self.t_estable} s)')
        t0, t_ok = time.time(), None
        while time.time() - t0 < self.t_carga_max and not self.detener:
            v = self.volts(5.0)
            if v is not None and v >= self.v_sal:
                t_ok = t_ok or time.time()
                if time.time() - t_ok >= self.t_estable:
                    break
            else:
                t_ok = None
            if self.v_manual >= 0:                      # simulacion: sube 0.05 V/s
                self.v_manual = min(8.2, self.v_manual + 0.05 * 0.5)
            time.sleep(0.5)
        else:
            self.log('tiempo maximo de carga alcanzado, continuo')
        self.log(f'carga terminada: {self.volts(5.0)} V')
        return True

    # ---------------- decision ----------------
    def decidir(self, recoger, entregar):
        """True si alcanza la bateria para hacer la tarea y regresar a C1."""
        v = self.volts_detenido()
        if v is None:
            self.log('sin lectura de bateria: hago la tarea')
            return True
        l1 = self.largo(recoger)
        l2 = self.largo(entregar, desde=recoger)
        l3 = self.largo(self.cargador, desde=entregar)
        if None in (l1, l2, l3):
            self.log(f'A* no encontro alguna ruta de {recoger}->{entregar}->{self.cargador}')
            return None
        L = l1 + l2 + l3
        v_fin = v - self.k * L
        ok = v_fin >= self.v_res and v > self.v_min
        self.ultima['decision'] = {
            'tarea': f'{recoger}->{entregar}', 'L1': round(l1, 2), 'L2': round(l2, 2),
            'L3_regreso': round(l3, 2), 'L_total': round(L, 2), 'v_ahora': round(v, 2),
            'v_final_estimado': round(v_fin, 2), 'v_reserva': self.v_res,
            'resultado': 'HACER_TAREA' if ok else 'IR_A_CARGAR'}
        self.log(f"decision {self.ultima['decision']}")
        return ok

    def fallar_tarea(self, nombre):
        self.fallos_seguidos += 1
        self.tarea_i += 1
        self.log(f'no se pudo llegar a {nombre}: salto a la siguiente tarea ({self.fallos_seguidos} fallos seguidos)')
        if self.fallos_seguidos >= 2:
            self.log('dos fallos seguidos: regreso a C1 para reiniciar el ciclo')
            self.estado = 'REGRESANDO_A_C1'
            if self.ir(self.cargador, vigilar_bateria=False) == 'OK':
                self.fallos_seguidos = 0
            else:
                self.log('tampoco llegue a C1: espero 10 s y reintento')
                time.sleep(10.0)

    # ---------------- ciclo principal ----------------
    def ciclo(self):
        time.sleep(3.0)
        while rclpy.ok() and not self.detener:
            recoger, entregar = self.tareas[self.tarea_i % len(self.tareas)]
            ok = self.decidir(recoger, entregar)
            if ok is None:
                self.tarea_i += 1                       # tarea imposible: saltar
                time.sleep(3.0)
                continue
            if not ok:
                self.cargar()
                continue                                # vuelve a decidir con la bateria nueva

            self.estado = 'YENDO_A_RECOGER'
            res = self.tramo(recoger)
            if res == 'BATERIA':
                self.cargar()
                continue
            if res != 'OK':
                self.fallar_tarea(recoger)
                continue
            self.estado = 'RECOGIENDO'
            self.log(f'recogiendo en {recoger}')
            time.sleep(self.t_recoger)

            self.estado = 'YENDO_A_ENTREGAR'
            res = self.tramo(entregar)
            if res == 'BATERIA':
                self.log('bateria baja con material a bordo: voy a cargar y luego entrego')
                self.cargar()
                res = self.tramo(entregar)
            if res != 'OK':
                self.fallar_tarea(entregar)
                continue
            if res == 'OK':
                self.fallos_seguidos = 0
                self.estado = 'ENTREGANDO'
                self.log(f'entregando en {entregar}')
                time.sleep(self.t_entregar)
                self.ultima['tareas_completadas'] = self.ultima.get('tareas_completadas', 0) + 1
            self.tarea_i += 1


def main():
    # Sin el manejador de senales de rclpy: Ctrl+C llega como KeyboardInterrupt y ROS sigue vivo
    # lo suficiente para cancelar la meta en Nav2 y detener el robot antes de cerrar.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    nodo = LogisticaAuto()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(nodo)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        nodo.detener = True
        nodo.get_logger().info('Deteniendo: cancelando todas las metas de Nav2')
        # CancelGoal vacio (id y tiempo en cero) = cancelar TODAS las metas de navigate_to_pose
        if nodo.cli_cancel.wait_for_service(timeout_sec=2.0):
            fut = nodo.cli_cancel.call_async(CancelGoal.Request())
            t0 = time.time()
            while not fut.done() and time.time() - t0 < 3.0:
                ex.spin_once(timeout_sec=0.1)
        t0 = time.time()
        while time.time() - t0 < 1.0:                       # frenar y enderezar
            nodo.pub_cmd.publish(Twist())
            time.sleep(0.05)
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
