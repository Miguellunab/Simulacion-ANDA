"""Mantiene las marcas confirmadas en el mundo y renueva el horizonte al caminar."""

from dataclasses import dataclass
from math import atan2, cos, degrees, floor, hypot, radians, sin

import numpy as np

from .corredor import CELDA, FILAS, Estilo, trazar
from .geometria import DESCONOCIDO, SUELO


HORIZONTE = FILAS * CELDA
UMBRAL_GIRO = 20.0
UMBRAL_LATERAL = 0.64
MARGEN_PASO = 0.08
ESCALON = 0.045


def suavizar(fraccion):
    t = max(0.0, min(1.0, fraccion))
    return t * t * (3.0 - 2.0 * t)


@dataclass
class Marca:
    id: int
    mundo: tuple
    local: np.ndarray
    fila: int
    inicio: float
    entrada: float
    retiro: float | None = None
    salida: float = 0.0
    opacidad_retiro: float = 1.0

    def opacidad(self, ahora):
        if self.retiro is not None and ahora >= self.retiro:
            return self.opacidad_retiro * (
                1.0 - suavizar((ahora - self.retiro) / self.salida) if self.salida else 0.0)
        if ahora < self.inicio:
            return 0.0
        return suavizar((ahora - self.inicio) / self.entrada) if self.entrada else 1.0


class Trayecto:
    def __init__(self, origen, rumbo, nivel, lateral=0.0):
        self.origen = origen.copy()
        self.rumbo = rumbo
        self.nivel = nivel
        self.lateral = lateral
        angulo = radians(rumbo)
        c, s = cos(angulo), sin(angulo)
        self.ejes = np.array([[c, -s], [s, c]])
        self.marcas = []

    def local(self, puntos):
        return np.einsum('...i,ij->...j', puntos[..., :2] - self.origen[:2], self.ejes)

    def candidatas(self, puntos, clases, posicion, estilo, plano, ruta=None, trazador=None):
        # Mueve la ventana por múltiplos de la separación sin alterar su fase.
        frente = self.local(posicion)[0]
        fila = floor(frente / estilo.separacion)
        base = self.origen.copy()
        base[:2] += self.ejes @ [fila * estilo.separacion, self.lateral]
        funcion = trazar if trazador is None else trazador
        extremos = funcion(puntos, clases, base, self.ejes[:, 0], estilo, plano, posicion, ruta)
        for a, b in zip(extremos[::2], extremos[1::2]):
            local = self.local(np.array([a, b]))
            indice = round((local[0, 0] + CELDA / 2) / estilo.separacion)
            yield indice, (a, b), local

    def descartar(self, posicion, obstaculos, paso, margen, comprobar_acceso=True):
        frente, lado = self.local(posicion)
        bloqueos = self.local(obstaculos)
        referencia = (frente, lado)
        seguras = []
        for marca in self.marcas:
            profundidad = marca.local[0, 0]
            if paso and (profundidad + MARGEN_PASO < frente or profundidad > frente + HORIZONTE):
                continue
            if (marca_bloqueada(marca.local, bloqueos, margen)
                    or (comprobar_acceso and acceso_bloqueado(referencia, marca.local, bloqueos))):
                if paso:
                    break
                continue
            seguras.append(marca)
            referencia = (profundidad, marca.local[:, 1].mean())
        self.marcas = seguras


def marca_bloqueada(marca, bloqueos, margen):
    frente, lado = bloqueos.T
    profundidad = marca[0, 0]
    return np.any((abs(frente - profundidad) <= margen)
                  & (lado >= marca[0, 1] - margen) & (lado <= marca[1, 1] + margen))


def acceso_bloqueado(referencia, marca, bloqueos):
    """Busca evidencia nueva en el acceso a la marca, incluso entre dos líneas."""
    inicio, lado = referencia
    fin = marca[0, 0]
    if fin <= inicio:
        return False
    entre = bloqueos[(bloqueos[:, 0] >= inicio) & (bloqueos[:, 0] < fin)]
    centro = lado + (marca[:, 1].mean() - lado) * (entre[:, 0] - inicio) / (fin - inicio)
    return np.any(abs(entre[:, 1] - centro) <= CELDA / 2)


class Anclaje:
    def __init__(self, estilo=Estilo()):
        self.estilo = estilo
        self.trayecto = None
        self.retirados = []
        self.sentido_giro = 0
        self.ultimo_giro_alto = None
        self.pausa_giro = None
        self.tiempo_giro = 0.0
        self.siguiente_id = 0
        self.ruta = []

    def actualizar(self, puntos, clases, posicion, frente, captura, ajustes, plano=None,
                   presentacion=None, trazador=None):
        ahora = captura if presentacion is None else presentacion
        if hypot(*frente[:2]) < 1e-6:
            return
        rumbo = degrees(atan2(frente[1], frente[0]))
        suelos = puntos[clases == SUELO, 2]
        if self.trayecto is None:
            if not len(suelos):
                return
            self.trayecto = Trayecto(posicion, rumbo, np.median(suelos))

        z = puntos[:, 2] - self.trayecto.nivel if plano is None else (
            puntos[:, 2] - plano.altura(puntos[:, :2]))
        otros = (clases != SUELO) & (clases != DESCONOCIDO)
        if plano is None:
            otros |= abs(z) > 0.035
        obstaculos = puntos[otros & (z <= 2.3)]
        self.trayecto.descartar(posicion, obstaculos, True, self.estilo.margen, plano is None)
        for retirado in self.retirados:
            retirado.descartar(posicion, obstaculos, False, self.estilo.margen)

        if self.confirmar_giro(rumbo, captura, ajustes) and len(suelos):
            nuevo = Trayecto(posicion, rumbo, np.median(suelos))
            self.extender(nuevo, puntos, clases, posicion, obstaculos, ahora, ajustes, plano,
                          trazador=trazador)
            if nuevo.marcas:
                self.adoptar(nuevo, ahora, ajustes)
                self.sentido_giro = 0
                self.ultimo_giro_alto = None
                self.tiempo_giro = 0.0
                return

        trayecto = self.trayecto
        lado = trayecto.local(posicion)[1]
        if abs(lado - trayecto.lateral) >= UMBRAL_LATERAL:
            lateral = floor(lado / CELDA + 0.5) * CELDA
            paralelo = Trayecto(trayecto.origen, trayecto.rumbo, trayecto.nivel, lateral)
            reutilizables = {marca.fila: marca for marca in trayecto.marcas}
            self.extender(paralelo, puntos, clases, posicion, obstaculos, ahora, ajustes, plano,
                          reutilizables, trazador=trazador)
            if paralelo.marcas:
                self.adoptar(paralelo, ahora, ajustes)
                return
        self.extender(self.trayecto, puntos, clases, posicion, obstaculos, ahora, ajustes, plano,
                      trazador=trazador)

    def confirmar_giro(self, rumbo, ahora, ajustes):
        delta = (rumbo - self.trayecto.rumbo + 180.0) % 360.0 - 180.0
        sentido = 1 if delta > 0 else -1
        if self.sentido_giro and abs(delta) >= 180 - UMBRAL_GIRO:
            sentido = self.sentido_giro
        if abs(delta) <= ajustes['zona_muerta_deg'] or sentido != self.sentido_giro:
            self.tiempo_giro = 0.0
            self.ultimo_giro_alto = None
            self.pausa_giro = None
        if abs(delta) <= UMBRAL_GIRO:
            if self.ultimo_giro_alto is not None:
                self.pausa_giro = ahora
            self.ultimo_giro_alto = None
            return False
        if self.pausa_giro is not None:
            if ahora - self.pausa_giro > 0.18:
                self.tiempo_giro = 0.0
            self.pausa_giro = None
        if self.ultimo_giro_alto is not None:
            intervalo = ahora - self.ultimo_giro_alto
            self.tiempo_giro = self.tiempo_giro + intervalo if 0 < intervalo <= 0.36 else 0.0
        self.sentido_giro = sentido
        self.ultimo_giro_alto = ahora
        return self.tiempo_giro >= ajustes['espera_giro_ms'] / 1000

    def extender(self, trayecto, puntos, clases, posicion, obstaculos, ahora, ajustes, plano,
                 reutilizables=None, trazador=None):
        if plano is not None:
            self.renovar(trayecto, puntos, clases, posicion, ahora, ajustes, plano, reutilizables,
                         trazador)
            return
        persona = trayecto.local(posicion)
        referencia = persona
        bloqueos = trayecto.local(obstaculos)
        existentes = {marca.fila: marca for marca in trayecto.marcas}
        # Al retroceder se vuelven a observar filas entre la persona y las
        # marcas existentes. Se pueden poblar con la misma fase de la rejilla.
        candidatas = {fila: (mundo, local)
                      for fila, mundo, local in trayecto.candidatas(
                          puntos, clases, posicion, self.estilo, plano, trazador=trazador)
                      if local[0, 0] > persona[0] and fila not in existentes}
        entrada = ajustes['entrada_ms'] / 1000
        nuevas = 0
        seguras = []
        for fila in sorted(existentes.keys() | candidatas.keys()):
            marca = existentes.get(fila)
            if marca is None:
                mundo, local = candidatas[fila]
                anterior = reutilizables.get(fila) if reutilizables is not None else None
                if anterior is not None and np.allclose(
                        local, anterior.local, rtol=0, atol=self.estilo.margen):
                    marca = anterior
            if marca is not None:
                local = marca.local
            if (marca_bloqueada(local, bloqueos, self.estilo.margen)
                    or acceso_bloqueado(referencia, local, bloqueos)):
                break
            if marca is None:
                inicio = ahora + nuevas * min(ESCALON, entrada)
                marca = Marca(self.siguiente_id, mundo, local, fila, inicio, entrada)
                self.siguiente_id += 1
                nuevas += 1
            seguras.append(marca)
            referencia = (local[0, 0], local[:, 1].mean())
        trayecto.marcas = seguras

    def renovar(self, trayecto, puntos, clases, posicion, ahora, ajustes, plano, reutilizables,
                trazador=None):
        """Revalida cada huella frente al corredor de la captura actual."""
        ruta = []
        anteriores = dict(reutilizables or {})
        anteriores.update((marca.fila, marca) for marca in trayecto.marcas)
        entrada = ajustes['entrada_ms'] / 1000
        seguras = []
        nuevas = 0
        for fila, mundo, local in trayecto.candidatas(
                puntos, clases, posicion, self.estilo, plano, ruta, trazador=trazador):
            anterior = anteriores.get(fila)
            if anterior is not None:
                altura = plano.altura(np.asarray(anterior.mundo)[:, :2])
                encaja = (anterior.local[0, 1] >= local[0, 1] - 0.002
                          and anterior.local[1, 1] <= local[1, 1] + 0.002
                          and np.max(abs(altura - np.asarray(anterior.mundo)[:, 2])) <= 0.045)
                if encaja:
                    seguras.append(anterior)
                    continue
            inicio = ahora + nuevas * min(ESCALON, entrada)
            if anterior is not None:
                inicio = anterior.inicio
            else:
                nuevas += 1
            seguras.append(Marca(self.siguiente_id, mundo, local, fila, inicio, entrada))
            self.siguiente_id += 1
        trayecto.marcas = seguras
        self.ruta = ruta

    def adoptar(self, nuevo, ahora, ajustes):
        conservadas = {marca.id for marca in nuevo.marcas}
        self.trayecto.marcas = [m for m in self.trayecto.marcas if m.id not in conservadas]
        salida = ajustes['salida_ms'] / 1000
        for indice, marca in enumerate(self.trayecto.marcas):
            retiro = ahora + indice * min(ESCALON, salida)
            marca.opacidad_retiro = marca.opacidad(retiro)
            marca.retiro = retiro
            marca.salida = salida
        if self.trayecto.marcas:
            self.retirados.append(self.trayecto)
        self.trayecto = nuevo

    def visibles(self, ahora):
        for trayecto in self.retirados:
            trayecto.marcas = [m for m in trayecto.marcas if ahora < m.retiro + m.salida]
        self.retirados = [t for t in self.retirados if t.marcas]
        actuales = [] if self.trayecto is None else self.trayecto.marcas[:self.estilo.cantidad]
        salientes = (m for trayecto in self.retirados for m in trayecto.marcas)
        fundidos = [(m, m.opacidad(ahora)) for m in salientes]
        fundidos.sort(key=lambda par: (par[1], par[0].retiro), reverse=True)
        activos = [(m, m.opacidad(ahora)) for m in actuales]
        for marca, opacidad in activos + fundidos[:self.estilo.cantidad]:
            if opacidad > 0.0:
                yield marca.id, marca.mundo, opacidad
