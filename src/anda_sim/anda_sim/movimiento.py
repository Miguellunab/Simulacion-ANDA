"""Marcha en el plano y colisiones con las cajas de la escena."""

from math import cos, hypot, sin, sqrt


MANDO_MARCHA = '/anda/movimiento'
VELOCIDAD_MARCHA = 1.2
RADIO_PERSONA = 0.24
ALTURA_MAXIMA_GAFAS = 2.25
POSICIONES_INICIALES = {'interior': (0.15, 0.0, 0.0), 'exterior': (-0.11, -0.40, 9.8)}


def paso_desde_mirada(avance, lateral, rumbo, segundos):
    """Convierte el mando local en un desplazamiento horizontal en el mundo."""
    paso = segundos * VELOCIDAD_MARCHA / max(1.0, hypot(avance, lateral))
    return (
        paso * (avance * cos(rumbo) - lateral * sin(rumbo)),
        paso * (avance * sin(rumbo) + lateral * cos(rumbo)),
    )


def avanzar(posicion, paso, terreno, obstaculos):
    """Barre el radio de la persona por cada eje, dejando libre el movimiento tangencial."""
    nueva = list(posicion)
    for eje, delta in enumerate(paso):
        if delta == 0.0:
            continue
        actual = nueva[eje]
        minimo = terreno.minimo[eje] + RADIO_PERSONA
        maximo = terreno.maximo[eje] - RADIO_PERSONA
        destino = max(minimo, min(maximo, actual + delta))
        perpendicular = 1 - eje
        fijo = nueva[perpendicular]
        for caja in obstaculos:
            separacion = max(caja.minimo[perpendicular] - fijo, fijo - caja.maximo[perpendicular], 0.0)
            if separacion >= RADIO_PERSONA:
                continue
            margen = sqrt(RADIO_PERSONA**2 - separacion**2)
            entrada = caja.minimo[eje] - margen
            salida = caja.maximo[eje] + margen
            if delta > 0.0 and actual <= entrada + 1e-9:
                destino = min(destino, entrada)
            elif delta < 0.0 and actual >= salida - 1e-9:
                destino = max(destino, salida)
        nueva[eje] = destino
    return tuple(nueva)
