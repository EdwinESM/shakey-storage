"""
mision_core.py - Logica de mision del AMR (sin ROS): protocolo con Node-RED, energia, carga, autonomo.

Es una maquina de estados que se avanza llamando a tick() (cada ~0.5 s). No bloquea: la navegacion
se maneja a traves de un objeto 'nav' (ver interfaz abajo), que en el robot es el adaptador de Nav2
(mision_mqtt.py) y en las pruebas es un simulador.

Protocolo (prefijo shakey/real/amr/1):  ver protocolo_robot_nodered.md
  entrada: cmd/orden, cmd/confirma, cmd/cancelar, cmd/modo, cmd/cargar, cmd/cargado, cmd/desconectado
  salida : mision/estado (retenido), mision/evento, mision/alerta

Interfaz de 'nav':
  nav.iniciar(nombre)      empieza a navegar a una estacion (no bloquea)
  nav.estado()             'IDLE' | 'ACTIVA' | 'OK' | 'FALLO'
  nav.cancelar()           aborta la navegacion en curso
  nav.odom_m()             metros recorridos acumulados (odometria)
  nav.pose()               (x, y) o None
  nav.largo(desde, hasta)  largo A* en metros entre estaciones ('desde' None = pose actual); None si no hay ruta
"""
import datetime
import random
import threading
import time
from collections import deque

try:
    from .bateria import FiltroBateria, mv_de_pct
except ImportError:  # pruebas sueltas
    from bateria import FiltroBateria, mv_de_pct


def _iso():
    return datetime.datetime.utcnow().strftime('%Y-%m-%dT%H:%M:%S.%f')[:-3] + 'Z'


def _r(x, n=1):
    return None if x is None else round(float(x), n)


class Mision:
    def __init__(self, cfg, nav, publicar, reloj=time.monotonic, rng=None, iso=_iso, log=None):
        self.cfg = cfg
        self.nav = nav
        self.publicar = publicar                  # publicar(subtopico, dict, qos, retain)
        self.reloj = reloj
        self.rng = rng or random.Random()
        self.iso = iso
        self.log = log or (lambda txt: None)
        self.lock = threading.RLock()

        self.est = {k.upper(): v for k, v in cfg['estaciones'].items()}
        self.cargador = cfg.get('cargador', 'C1').upper()
        self.recogidas = [x.upper() for x in cfg.get('recogidas', ['S1', 'S2'])]
        self.entregas = [x.upper() for x in cfg.get('entregas', ['D1', 'D2'])]
        b = cfg['bateria']
        self.k = float(b.get('k_pct_por_m', 1.11))
        self.fijo = float(b.get('fijo_pct_por_tramo', 0.5))
        self.reserva = float(b.get('reserva_pct', 10))
        self.margen = float(b.get('margen_salida_pct', 5))
        self.soc_listo = float(b.get('soc_listo_pct', 42))
        self.soc_critico = float(b.get('soc_critico_pct', 0))
        self.soc_bajo = float(b.get('soc_bajo_pct', 20))
        self.meta_normal = float(b.get('meta_normal_mv', 7800))
        self.meta_llena = float(b.get('meta_llena_mv', 8200))
        self.estable_s = float(b.get('estable_s', 10))
        self.carga_max_s = float(b.get('carga_max_min', 90)) * 60
        # el cable de carga se quita a mano: al terminar la carga no sale solo hasta recibir cmd/desconectado
        self.esperar_desc = bool(b.get('confirmar_desconexion', b.get('esperar_desconexion', True)))
        self.desc_max_s = float(b.get('desconexion_max_s', 0))           # 0 = espera sin limite; >0 = sale solo tras estos segundos
        self.desc_alerta_s = float(b.get('desconexion_alerta_s', 60))    # cada cuanto se repite la alerta
        self.soc_manual = float(b.get('soc_manual', -1.0))
        self.sim_carga_pct_s = float(b.get('sim_carga_pct_s', 1.0))
        self.filtro = FiltroBateria(b.get('v_cero_mv', 6400), b.get('v_cien_mv', 8200), b.get('ventana_muestras', 100),
                                    b.get('min_muestras', 10), b.get('offset_cargador_mv', 0), b.get('ventana_corta_muestras', 20))
        o = cfg.get('ordenes', {})
        self.gracia_s = float(o.get('gracia_tras_orden_s', 3))
        self.confirm_timeout = float(o.get('confirm_timeout_s', 300))
        self.recordar = int(o.get('recordar_ordenes', 20))
        a = cfg.get('autonomo', {})
        self.espera_auto = float(a.get('espera_en_estacion_s', 5))
        self.evitar_repetir = bool(a.get('evitar_repetir', True))

        # --- estado ---
        self.estado = 'INICIANDO'
        self.modo_auto = bool(a.get('activo', False))
        self.orden = None            # orden manual activa
        self.auto = None             # tarea autonoma activa {'o','d'}
        self.last_auto = None
        self.n_auto = 0
        self.fallos_seguidos = 0
        self.mover = None           # {'target','estado','al_llegar','lanzada'}
        self.pausa = None           # {'t0','estado'} mientras esta DETENIDO por cmd/stop
        self.espera = None          # {'tipo','hasta'}
        self.carga = None           # {'motivo','meta_mv','t0','estable','salir_pct','t_desvio'}
        self.cargando = False
        self.cable = False          # cable de carga conectado (cargando o esperando que lo quiten)
        self.esp_desc = None        # {'t0','ultima','razon'} mientras espera el aviso de desconexion
        self.reanudar = None
        self.ubic = self.cargador    # estacion donde esta parado (None = en camino)
        self.gracia = 0.0
        self.no_recargar_hasta = 0.0
        self.reintento_carga = 0.0
        self.fallos_carga = 0
        self.alerta_baja_activa = False
        self.vistos = deque(maxlen=self.recordar)
        self.boot_id = int(time.time())     # cambia cada vez que arranca el nodo: Node-RED lo usa para descartar ordenes viejas
        self.seq = {}
        self.ultimo = {}
        self.sim_soc = self.soc_manual if self.soc_manual >= 0 else None
        self._t_prev = self.reloj()
        self._t_estado = 0.0
        self._odom_leg = 0.0

    # ------------------------------------------------------------------ utilidades
    def now(self):
        return self.reloj()

    def on_bateria(self, mv):
        with self.lock:
            self.filtro.agregar(mv, self.cargando or self.cable)

    def soc(self):
        if self.sim_soc is not None:
            return self.sim_soc
        return self.filtro.soc()

    def soc_dec(self):
        """SOC para tomar decisiones (conservador); el que se muestra es soc()."""
        if self.sim_soc is not None:
            return self.sim_soc
        return self.filtro.soc_decision()

    def mv(self):
        if self.sim_soc is not None:
            return mv_de_pct(self.sim_soc)
        return self.filtro.mv()

    def _evt(self, nombre, order_id=None, **extra):
        key = 'auto' if order_id is None else str(order_id)
        self.seq[key] = self.seq.get(key, 0) + 1
        e = {'evento': nombre, 'order_id': order_id, 'seq': self.seq[key], 'ts': self.iso()}
        e.update(extra)
        if key != 'auto':
            self.ultimo[key] = e
        self.log(f'EVENTO {nombre} {order_id if order_id is not None else ""} {extra if extra else ""}')
        self.publicar('mision/evento', e, 1, False)

    def _alerta(self, tipo, severidad, **extra):
        d = {'tipo': tipo, 'severidad': severidad, 'soc': _r(self.soc()), 'ts': self.iso()}
        d.update(extra)
        self.log(f'ALERTA {d}')
        self.publicar('mision/alerta', d, 1, False)

    def _oid(self):
        return self.orden['order_id'] if self.orden else None

    def estado_dict(self):
        s = self.soc()
        m = self.mv()
        p = self.nav.pose()
        return {'t': self.iso(), 'online': True, 'estado': self.estado, 'modo_auto': self.modo_auto,
                'orden_activa': self._oid(), 'destino': self.mover['target'] if self.mover else None,
                'mv': None if m is None else int(round(m)), 'soc': _r(s), 'cargando': self.cargando,
                'pose': None if p is None else [round(p[0], 2), round(p[1], 2)],
                'tarea_auto': (self.auto['o'] + '-' + self.auto['d']) if self.auto else None,
                'ubic': self.ubic, 'k_pct_m': self.k, 'cable': self.cable,
                'estado_previo': self.pausa['estado'] if self.pausa else None,
                'boot_id': self.boot_id}

    def _publicar_estado(self, forzar=False):
        ahora = self.now()
        if not forzar and ahora - self._t_estado < 1.0:
            return
        self._t_estado = ahora
        self.publicar('mision/estado', self.estado_dict(), 1, True)

    # ------------------------------------------------------------------ energia
    def necesario(self, paradas, desde='__ubic__'):
        """(L_total_m, pct_necesario) para ir desde la posicion actual por las paradas y volver al cargador.
        None si alguna parada no tiene ruta."""
        prev = self.ubic if desde == '__ubic__' else desde
        total, tramos = 0.0, 0
        for p in list(paradas) + [self.cargador]:
            if prev == p:
                l = 0.0
            else:
                l = self.nav.largo(prev, p)
            if l is None:
                if p == self.cargador and total > 0:
                    l = total                    # sin ruta de regreso: estimacion conservadora
                else:
                    return None
            total += l
            tramos += 1
            prev = p
        return total, self.k * total + self.fijo * tramos + self.reserva

    # ------------------------------------------------------------------ navegacion
    def _ir(self, destino, estado, al_llegar):
        if self.mover and self.mover.get('lanzada'):
            self.nav.cancelar()
        self.mover = {'target': destino, 'estado': estado, 'al_llegar': al_llegar, 'lanzada': False}
        self.estado = estado

    def _parar_nav(self):
        if self.mover and self.mover.get('lanzada'):
            self.nav.cancelar()
        elif self.nav.estado() == 'ACTIVA':
            self.nav.cancelar()
        self.mover = None

    def _ir_a_cargar(self, motivo, meta_mv, reanudar):
        self.carga = {'motivo': motivo, 'meta_mv': meta_mv, 't0': None, 'estable': 0.0, 'salir_pct': None,
                      't_desvio': self.now()}
        self.reanudar = reanudar
        self._evt('SALIO_A_CARGAR', self._oid(), motivo=motivo, soc=_r(self.soc()))
        self._ir(self.cargador, 'YENDO_A_CARGAR', 'cargador')

    def _continuar(self):
        if self.reanudar:
            r, self.reanudar = self.reanudar, None
            self._ir(r['target'], r['estado'], r['al_llegar'])
        elif self.orden:
            self.orden['fase'] = 'a_origen'
            self._ir(self.orden['origin'], 'YENDO_A_ORIGEN', 'origen')
        else:
            self.estado = 'LIBRE'
            self.mover = None
            self.gracia = self.gracia_s

    def _salir_pct(self):
        """SOC con el que se puede salir del cargador para la orden activa (necesario + margen)."""
        if not self.orden:
            return None
        o = self.orden
        paradas = [o['origin'], o['destination']] if o['fase'] in ('cargando', 'a_origen') else [o['destination']]
        n = self.necesario(paradas, desde=self.cargador)
        if n is None:
            return None
        return min(100.0, n[1] + self.margen)

    def _pedir_desconexion(self, razon):
        """Termino la carga pero el cable sigue puesto: avisa y espera cmd/desconectado."""
        self.cargando = False
        self.carga = None
        if not self.esperar_desc:
            self.cable = False
            return False
        self.cable = True
        ahora = self.now()
        self.esp_desc = {'t0': ahora, 'ultima': ahora, 'razon': razon,
                         'hasta': (ahora + self.desc_max_s) if self.desc_max_s > 0 else None}
        self.estado = 'ESPERANDO_DESCONEXION'
        self.espera = None
        self.mover = None
        self._evt('ESPERANDO_DESCONEXION', self._oid(), soc=_r(self.soc()), razon=razon)
        self._alerta('DESCONECTAR_CARGADOR', 'MEDIA', soc=_r(self.soc()), motivo=razon)
        return True

    def _liberar_cable(self, motivo='CONFIRMADO'):
        """Llego cmd/desconectado (o vencio desconexion_max_s): sigue con lo que estaba haciendo."""
        e, self.esp_desc = self.esp_desc, None
        self.cable = False
        dur = self.now() - e['t0']
        if self.orden:
            self.orden['carga_s'] += dur
        self._evt('CARGADOR_DESCONECTADO', self._oid(), espera_s=_r(dur), razon=motivo)
        self._continuar()

    def _vigilar_desconexion(self, ahora):
        e = self.esp_desc
        if e and e.get('hasta') is not None and ahora >= e['hasta']:
            self._alerta('DESCONEXION_TIEMPO', 'MEDIA', espera_s=_r(ahora - e['t0'], 0))
            self._liberar_cable('TIEMPO')
            return
        if e and ahora - e['ultima'] >= self.desc_alerta_s:
            e['ultima'] = ahora
            self._alerta('DESCONECTAR_CARGADOR', 'MEDIA', soc=_r(self.soc()), motivo=e['razon'],
                         espera_s=_r(ahora - e['t0'], 0))

    def _fin_carga(self, razon, espera=True):
        c = self.carga
        dur = self.now() - (c['t0'] if c and c['t0'] is not None else self.now())
        self.cargando = False
        self._evt('CARGA_FIN', self._oid(), soc=_r(self.soc()), dur_s=_r(dur), razon=razon)
        if self.orden and c:
            self.orden['carga_s'] += self.now() - c['t_desvio']
            self.orden['cargo'] = True
        if razon == 'TOPE':
            self.no_recargar_hasta = self.now() + 300
        self.carga = None
        self.fallos_carga = 0
        if espera and self._pedir_desconexion(razon):
            return
        self.cable = False
        self._continuar()

    def _al_llegar(self, que):
        self.mover = None
        if que == 'origen':
            self._evt('LLEGO_ORIGEN', self._oid(), station=self.orden['origin'])
            self.estado = 'ESPERANDO_RECOGIDA'
            self.espera = {'tipo': 'rec', 'hasta': self.now() + self.confirm_timeout}
        elif que == 'destino':
            self._evt('LLEGO_DESTINO', self._oid(), station=self.orden['destination'])
            self.estado = 'ESPERANDO_ENTREGA'
            self.espera = {'tipo': 'ent', 'hasta': self.now() + self.confirm_timeout}
        elif que == 'cargador':
            self.cargando = True
            self.cable = True
            self.estado = 'CARGANDO'
            self.carga['t0'] = self.now()
            self.carga['estable'] = 0.0
            self.carga['salir_pct'] = self._salir_pct()
            self._evt('CARGA_INICIO', self._oid(), soc=_r(self.soc()), meta_mv=self.carga['meta_mv'])
        elif que == 'auto_o':
            self.estado = 'AUTO_ESPERA'
            self.espera = {'tipo': 'auto_o', 'hasta': self.now() + self.espera_auto}
        elif que == 'auto_d':
            self.estado = 'AUTO_ESPERA'
            self.espera = {'tipo': 'auto_d', 'hasta': self.now() + self.espera_auto}
        elif que == 'retorno':
            self.estado = 'LIBRE'
            self.fallos_seguidos = 0
            self.gracia = self.gracia_s

    def _fallo_nav(self):
        m, self.mover = self.mover, None
        al = m['al_llegar']
        self.ubic = None
        self._alerta('NAV_FALLO', 'ALTA', destino=m['target'])
        if al in ('origen', 'destino'):
            self._evt('ORDEN_FALLIDA', self._oid(), motivo='NAV')
            self.orden = None
            self.reanudar = None
            self.estado, self.gracia = 'LIBRE', self.gracia_s
        elif al == 'cargador':
            self.fallos_carga += 1
            if self.fallos_carga >= 3 and self.orden:
                self._evt('ORDEN_FALLIDA', self._oid(), motivo='NAV')
                self.orden = None
                self.carga = None
                self.reanudar = None
                self.estado, self.gracia = 'LIBRE', 10.0
            else:
                self.estado = 'FALLO'
                self.reintento_carga = self.now() + 10
        else:                                        # tarea autonoma o retorno
            self.auto = None
            self.fallos_seguidos += 1
            self.estado, self.gracia = 'LIBRE', 10.0 if al == 'retorno' else self.gracia_s
            if self.fallos_seguidos >= 2 and al != 'retorno':
                self.log('dos fallos seguidos: regreso a C1')
                self._ir(self.cargador, 'YENDO_A_CARGAR', 'retorno')

    def _poll_nav(self):
        m = self.mover
        if not m:
            return
        if not m['lanzada']:
            if self.nav.estado() == 'ACTIVA':
                return                                # espera a que termine la meta cancelada
            if self.sim_soc is not None:
                m['L_sim'] = self.nav.largo(self.ubic, m['target'])
            self.ubic = None
            self.nav.iniciar(m['target'])
            m['lanzada'] = True
            return
        r = self.nav.estado()
        if r == 'OK':
            self.ubic = m['target']
            if self.sim_soc is not None and m.get('L_sim'):
                self.sim_soc = max(0.0, self.sim_soc - (self.k * m['L_sim'] + self.fijo))
            self._al_llegar(m['al_llegar'])
        elif r == 'FALLO':
            self._fallo_nav()
        elif r == 'IDLE':
            m['lanzada'] = False                      # la meta se cancelo desde fuera: se relanza

    # ------------------------------------------------------------------ comandos
    def on_cmd(self, sub, p):
        with self.lock:
            p = p if isinstance(p, dict) else {}
            if sub in ('stop', 'parar'):
                self._detener(p)
            elif sub in ('reanudar', 'continuar'):
                self._reanudar(p)
            elif sub == '_loc_dudosa':                # lo manda el nodo ROS si AMCL no quedo seguro al reanudar
                self._alerta('LOC_DUDOSA', 'ALTA', cov_xy=p.get('cov_xy'))
            elif sub == 'orden' and self.pausa:
                oid = p.get('order_id')
                self._evt('ORDEN_RECHAZADA', oid, motivo='DETENIDO')
            elif sub == 'confirma' and self.pausa:
                self._evt('CONFIRM_IGNORADA', p.get('order_id'), tipo=p.get('tipo'), motivo='DETENIDO')
            elif sub == 'cancelar' and self.pausa:
                # suelta la orden pero sigue DETENIDO; al reanudar queda en el estado que deje la cancelacion
                self._cancelar(p)
                self.pausa['estado'] = self.estado
                self.estado = 'DETENIDO'
            elif sub in ('cargar', 'modo', 'cargado') and self.pausa:
                self._evt('CMD_IGNORADO', self._oid(), cmd=sub, motivo='DETENIDO')
            elif sub == 'orden':
                self._recibir_orden(p)
            elif sub == 'confirma':
                self._confirmar(p)
            elif sub == 'cancelar':
                self._cancelar(p)
            elif sub == 'modo':
                self._modo(p)
            elif sub == 'cargar':
                if not self.orden and not self.cargando and not self.esp_desc:
                    self.auto = None
                    self.espera = None
                    self._ir_a_cargar('MANUAL', self.meta_normal, None)
            elif sub == 'cargado':
                if self.cargando:
                    self._fin_carga('FORZADO')
            elif sub == 'desconectado':
                if self.esp_desc:
                    self._liberar_cable()
                elif self.cargando:                   # lo quitaron antes de terminar: se da por terminada la carga
                    self._fin_carga('DESCONECTADO', espera=False)
            self._publicar_estado(True)

    def _recibir_orden(self, o):
        oid = o.get('order_id')
        if oid is None:
            return
        key = str(oid)
        if key in self.vistos:                        # idempotencia: reenvia el ultimo evento
            u = self.ultimo.get(key)
            if u:
                self.publicar('mision/evento', u, 1, False)
            return
        if self.orden:
            self._evt('ORDEN_RECHAZADA', oid, motivo='OCUPADO')
            return
        s = self.soc_dec()
        if s is None:
            self._evt('ORDEN_RECHAZADA', oid, motivo='SIN_SOC')
            return
        org, dst = str(o.get('origin', '')).upper(), str(o.get('destination', '')).upper()
        if org not in self.recogidas or dst not in self.entregas:
            self._evt('ORDEN_RECHAZADA', oid, motivo='ESTACION')
            return
        n = self.necesario([org, dst])
        if n is None:
            self._evt('ORDEN_RECHAZADA', oid, motivo='SIN_RUTA')
            return
        L, need = n
        self.vistos.append(key)
        cargando_ya = self.cargando
        if self.auto:                                 # prioridad: la orden manual gana
            self.auto = None
            self.espera = None
            self._parar_nav()
            self._evt('AUTO_ABORTADA', None)
        hace = s >= need
        requiere = (s < need + self.margen) if cargando_ya else (not hace)
        self.orden = {'order_id': oid, 'origin': org, 'destination': dst, 'fase': 'a_origen', 't0': self.now(),
                      'odom0': self.nav.odom_m(), 'soc0': s, 'carga_s': 0.0, 'cargo': False}
        self._evt('ORDEN_ACEPTADA', oid, L_m=_r(L, 2), soc_ini=_r(s), necesario_pct=_r(need), requiere_carga=bool(requiere))
        if self.esp_desc:                             # carga terminada, esperando que quiten el cable
            if hace:
                self.orden['fase'] = 'a_origen'       # sale en cuanto avisen la desconexion
            else:                                     # no alcanza: sigue cargando con el cable puesto
                self.esp_desc = None
                self.cargando = True
                self.estado = 'CARGANDO'
                t = self.now()
                self.carga = {'motivo': 'ENERGIA_ORDEN', 'meta_mv': self.meta_normal, 't0': t, 'estable': 0.0,
                              'salir_pct': None, 't_desvio': t}
                self.orden['fase'] = 'cargando'
                self.carga['salir_pct'] = self._salir_pct()
                self._evt('SALIO_A_CARGAR', oid, motivo='ENERGIA_ORDEN', adoptada=True, soc=_r(s))
                self._evt('CARGA_INICIO', oid, soc=_r(s), meta_mv=self.meta_normal)
        elif cargando_ya:                             # ya esta en el cargador: la orden "adopta" la carga
            self.orden['fase'] = 'cargando'
            self.carga['salir_pct'] = self._salir_pct()
            if self.carga['salir_pct'] is not None and s >= self.carga['salir_pct']:
                self._fin_carga('INTERRUMPIDA')
            else:
                self.carga['t_desvio'] = self.now()
                self._evt('SALIO_A_CARGAR', oid, motivo='ENERGIA_ORDEN', adoptada=True, soc=_r(s))
        elif hace:
            self.carga = None
            self.reanudar = None
            self.orden['fase'] = 'a_origen'
            self._ir(org, 'YENDO_A_ORIGEN', 'origen')
        else:
            self.orden['fase'] = 'cargando'
            self._ir_a_cargar('ENERGIA_ORDEN', self.meta_normal, None)

    def _confirmar(self, c):
        oid = c.get('order_id')
        if not self.orden or oid is None or str(oid) != str(self.orden['order_id']):
            self._evt('CONFIRM_IGNORADA', oid, tipo=c.get('tipo'), motivo='SIN_ORDEN')
            return
        tipo = c.get('tipo')
        if tipo == 'RECOGIDA' and self.estado == 'ESPERANDO_RECOGIDA':
            self.espera = None
            self._evt('SALIO_A_DESTINO', self._oid())
            self.orden['fase'] = 'a_destino'
            self._ir(self.orden['destination'], 'YENDO_A_DESTINO', 'destino')
        elif tipo == 'ENTREGA' and self.estado == 'ESPERANDO_ENTREGA':
            self.espera = None
            o = self.orden
            s = self.soc()
            usada = None if (o['cargo'] or s is None or o['soc0'] is None) else round(o['soc0'] - s, 1)
            self._evt('ORDEN_COMPLETA', o['order_id'], distancia_m=_r(self.nav.odom_m() - o['odom0'], 2),
                      bateria_usada_pct=usada, duracion_s=_r(self.now() - o['t0']), carga_s=_r(o['carga_s']))
            self.orden = None
            self.estado, self.gracia = 'LIBRE', self.gracia_s
        else:
            self._evt('CONFIRM_IGNORADA', oid, tipo=tipo, motivo='FASE_' + self.estado)

    def _cancelar(self, c):
        if not self.orden:
            return
        oid = c.get('order_id')
        if oid is not None and str(oid) != str(self.orden['order_id']):
            return
        id_ = self.orden['order_id']
        self.orden = None
        self._parar_nav()
        self.espera = None
        self.reanudar = None
        en_cable = self.cargando or bool(self.esp_desc)
        self.cargando = False
        self.carga = None
        self._evt('ORDEN_CANCELADA', id_)
        if en_cable:                                  # el cable sigue puesto: hay que esperar el aviso
            if self.esp_desc:
                self.estado = 'ESPERANDO_DESCONEXION'
            elif self._pedir_desconexion('CANCELADA'):
                return
            else:
                self.estado, self.gracia = 'LIBRE', self.gracia_s
        else:
            self.estado, self.gracia = 'LIBRE', self.gracia_s

    def _modo(self, p):
        self.modo_auto = bool(p.get('autonomo'))
        if not self.modo_auto and self.auto:
            self.auto = None
            self.espera = None
            self._parar_nav()
            self.estado, self.gracia = 'LIBRE', self.gracia_s
        if self.carga and not self.orden:            # la meta de carga sigue al modo
            self.carga['meta_mv'] = self.meta_llena if self.modo_auto else self.meta_normal
        self._evt('MODO_CAMBIADO', None, autonomo=self.modo_auto)

    # ------------------------------------------------------------------ ciclo
    # ------------------------------------------------------------------ paro manual
    def _detener(self, p):
        """cmd/stop: frena y congela todo (orden, autonomo, carga) para poder mover el robot a mano."""
        if self.pausa:
            return                                    # STOP repetido (QoS 1): se ignora
        if self.mover and self.mover.get('lanzada'):
            self.nav.cancelar()
            self.mover['lanzada'] = False             # al reanudar se vuelve a lanzar la misma meta
        elif self.nav.estado() == 'ACTIVA':
            self.nav.cancelar()
        self.pausa = {'t0': self.now(), 'estado': self.estado}
        self.estado = 'DETENIDO'
        self._evt('DETENIDO', self._oid(), estado_previo=self.pausa['estado'],
                  motivo=str(p.get('motivo', p.get('origen', 'MANUAL'))))
        self._alerta('ROBOT_DETENIDO', 'MEDIA')

    def _reanudar(self, p):
        """cmd/reanudar: sigue con lo que estaba haciendo (los tiempos de espera no cuentan la pausa)."""
        if not self.pausa:
            self._evt('REANUDAR_IGNORADO', self._oid(), motivo='NO_DETENIDO')
            return
        e, self.pausa = self.pausa, None
        dur = self.now() - e['t0']
        if self.espera and self.espera.get('hasta') is not None:
            self.espera['hasta'] += dur
        if self.esp_desc and self.esp_desc.get('hasta') is not None:
            self.esp_desc['hasta'] += dur
        if self.carga and self.carga.get('t0') is not None:
            self.carga['t0'] += dur
        self.estado = e['estado']
        self.ubic = None                              # lo pudieron mover: se planea desde donde quedo
        self._evt('REANUDADO', self._oid(), pausa_s=_r(dur))

    def tick(self):
        with self.lock:
            ahora = self.now()
            dt = min(2.0, ahora - self._t_prev)
            self._t_prev = ahora
            if self.pausa:                            # detenido: no navega, no decide, solo reporta
                self._publicar_estado()
                return
            self._poll_nav()
            self._vigilar_bateria()
            self._cargar(dt, ahora)
            self._vigilar_desconexion(ahora)
            self._esperas(ahora)
            self._libre(dt, ahora)
            if self.estado == 'INICIANDO' and self.soc() is not None:
                self.estado, self.gracia = 'LIBRE', self.gracia_s
            if self.estado == 'FALLO' and self.reintento_carga and ahora >= self.reintento_carga and self.carga:
                self.reintento_carga = 0.0
                self._ir(self.cargador, 'YENDO_A_CARGAR', 'cargador')
            self._publicar_estado()

    def _vigilar_bateria(self):
        s = self.soc_dec()
        if s is None:
            return
        if s < self.soc_bajo and not self.alerta_baja_activa and not self.cargando and not self.cable:
            self.alerta_baja_activa = True
            self._alerta('BATERIA_BAJA', 'MEDIA')
        elif s > self.soc_bajo + 10:
            self.alerta_baja_activa = False
        m = self.mover
        if (m and m['lanzada'] and not self.cargando and m['al_llegar'] not in ('cargador', 'retorno')
                and s <= self.soc_critico):
            self._alerta('BATERIA_CRITICA', 'ALTA')
            reanudar = {'target': m['target'], 'estado': m['estado'], 'al_llegar': m['al_llegar']}
            self._ir_a_cargar('BATERIA_CRITICA', self.meta_normal, reanudar)

    def _cargar(self, dt, ahora):
        if not (self.cargando and self.carga):
            return
        c = self.carga
        if self.sim_soc is not None:
            self.sim_soc = min(100.0, self.sim_soc + self.sim_carga_pct_s * dt)
        s = self.soc()
        m = self.mv()
        dur = ahora - c['t0']
        if c['salir_pct'] is not None and s is not None and s >= c['salir_pct']:
            self._fin_carga('SUFICIENTE_PARA_ORDEN')
            return
        if m is not None and m >= c['meta_mv']:
            c['estable'] += dt
            if c['estable'] >= self.estable_s:
                self._fin_carga('META')
                return
        else:
            c['estable'] = 0.0
        if dur > self.carga_max_s:
            self._alerta('CARGA_TOPE', 'ALTA', dur_s=_r(dur, 0))
            self._fin_carga('TOPE')

    def _esperas(self, ahora):
        e = self.espera
        if not e:
            return
        if e['tipo'] in ('rec', 'ent'):
            if ahora > e['hasta']:
                self._evt('ORDEN_FALLIDA', self._oid(), motivo='CONFIRM_TIMEOUT')
                self.orden = None
                self.espera = None
                self.estado, self.gracia = 'LIBRE', self.gracia_s
        elif ahora >= e['hasta']:
            tp, self.espera = e['tipo'], None
            if tp == 'auto_o' and self.auto:
                self._ir(self.auto['d'], 'AUTO_YENDO', 'auto_d')
            elif tp == 'auto_d':
                self.n_auto += 1
                self.fallos_seguidos = 0
                self._evt('AUTO_TAREA_COMPLETA', None, tarea=(self.auto['o'] + '-' + self.auto['d']) if self.auto else '', n=self.n_auto)
                self.auto = None
                self.estado, self.gracia = 'LIBRE', 0.0

    def _libre(self, dt, ahora):
        if not (self.estado == 'LIBRE' and not self.orden and not self.mover and not self.cargando and not self.espera):
            return
        if self.gracia > 0:
            self.gracia -= dt
            return
        s = self.soc_dec()
        if s is None:
            return
        if self.modo_auto:
            combos = [(o, d) for o in self.recogidas for d in self.entregas]
            if self.evitar_repetir and self.last_auto:
                combos = [c for c in combos if c[0] + '-' + c[1] != self.last_auto] or combos
            o, d = combos[self.rng.randrange(len(combos))]
            n = self.necesario([o, d])
            if n is None:
                self.gracia = 5.0
                return
            if s < n[1]:
                self._ir_a_cargar('AUTO_ENERGIA', self.meta_llena, None)
            else:
                self.auto = {'o': o, 'd': d}
                self.last_auto = o + '-' + d
                self._evt('AUTO_TAREA_INICIO', None, tarea=self.last_auto)
                self._ir(o, 'AUTO_YENDO', 'auto_o')
        elif s < self.soc_listo and ahora >= self.no_recargar_hasta:
            self._ir_a_cargar('LISTO', self.meta_normal, None)
