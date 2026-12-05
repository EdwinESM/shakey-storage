"""Curva y filtro de bateria del MentorPi (definicion del equipo).

  v < v_cero            ->   0 %
  v_cero <= v <= v_cien -> (v - v_cero) / (v_cien - v_cero) * 100
  v > v_cien            -> 100 %

El % se calcula SIEMPRE sobre el mV filtrado (media movil de 'ventana' muestras).
Con el cargador conectado el voltaje se lee ~offset mV mas alto que en reposo (medido en F0: al
desconectarlo baja ~100-130 mV), asi que a cada muestra tomada con el cargador puesto se le resta ese offset.
"""
from collections import deque


def pct_de_mv(mv, v_cero=6400.0, v_cien=8200.0):
    if mv <= v_cero:
        return 0.0
    if mv >= v_cien:
        return 100.0
    return (mv - v_cero) / (v_cien - v_cero) * 100.0


def mv_de_pct(pct, v_cero=6400.0, v_cien=8200.0):
    return v_cero + max(0.0, min(100.0, pct)) / 100.0 * (v_cien - v_cero)


class FiltroBateria:
    def __init__(self, v_cero=6400.0, v_cien=8200.0, ventana=100, min_muestras=10, offset_cargador_mv=0.0, ventana_corta=0):
        self.v_cero, self.v_cien = float(v_cero), float(v_cien)
        self.min_muestras = int(min_muestras)
        self.offset = float(offset_cargador_mv)
        self.buf = deque(maxlen=int(ventana))
        self.corta = deque(maxlen=int(ventana_corta)) if ventana_corta else None

    def agregar(self, mv, cargando=False):
        v = float(mv) - (self.offset if cargando else 0.0)
        self.buf.append(v)
        if self.corta is not None:
            self.corta.append(v)

    def n(self):
        return len(self.buf)

    def mv(self):
        """mV filtrado, o None si todavia hay pocas muestras."""
        if len(self.buf) < self.min_muestras:
            return None
        return sum(self.buf) / len(self.buf)

    def soc(self):
        m = self.mv()
        return None if m is None else pct_de_mv(m, self.v_cero, self.v_cien)

    def soc_decision(self):
        """SOC para DECIDIR: el menor entre la ventana larga (100) y la corta (20).
        Con el robot en marcha la ventana larga va atrasada (lee de mas); la corta lo evita."""
        m = self.mv()
        if m is None:
            return None
        if self.corta is not None and len(self.corta) >= self.min_muestras:
            m = min(m, sum(self.corta) / len(self.corta))
        return pct_de_mv(m, self.v_cero, self.v_cien)
