"""Modelos reproducibles de captura y seguimiento sintéticos."""

from collections import deque

import numpy as np


class Sensores:
    def __init__(self, semilla, instante):
        self.rng = np.random.default_rng(semilla)
        self.inicio = instante
        self.historial = deque()
        self.cola = deque()

    def guardar_pose(self, instante, estado, base):
        self.historial.append((instante, np.array(estado), np.array(base)))
        while len(self.historial) > 2 and instante - self.historial[1][0] > 1.0:
            self.historial.popleft()

    def seguimiento(self, instante, ajustes):
        periodo = ajustes['periodo_fallo_s']
        if periodo <= 0:
            return True
        return (instante - self.inicio) % (periodo + ajustes['duracion_fallo_s']) < periodo

    def estimar(self, instante, ajustes):
        objetivo = instante - ajustes['desfase_ms'] / 1000
        anterior = self.historial[0]
        siguiente = anterior
        for muestra in self.historial:
            siguiente = muestra
            if muestra[0] >= objetivo:
                break
            anterior = muestra
        t0, pose0, base0 = anterior
        t1, pose1, base1 = siguiente
        alfa = np.clip((objetivo - t0) / (t1 - t0), 0, 1) if t1 > t0 else 0
        delta_pose = pose1 - pose0
        delta_base = base1 - base0
        for delta in (delta_pose, delta_base):
            delta[3:] = (delta[3:] + 180) % 360 - 180
        pose = pose0 + alfa * delta_pose
        base = base0 + alfa * delta_base
        deriva = (instante - self.inicio) * ajustes['deriva_cm_s'] / 100
        for estado in (pose, base):
            estado[0] += deriva
            estado[3] += ajustes['error_pitch_deg']
            estado[4] += ajustes['error_yaw_deg']
        pose[5] += ajustes['error_roll_deg']
        return pose, base

    def degradar(self, puntos, ajustes):
        conservar = np.ones(len(puntos), dtype=bool)
        if ajustes['perdida_pct']:
            conservar = self.rng.random(len(puntos)) >= ajustes['perdida_pct'] / 100
        puntos = puntos[conservar]
        if ajustes['ruido_cm']:
            distancia = np.linalg.norm(puntos, axis=1)
            ruido = self.rng.normal(0, ajustes['ruido_cm'] / 100, len(puntos))
            puntos = puntos * (np.maximum(0.05, distancia + ruido) / distancia)[:, None]
        return puntos, conservar
