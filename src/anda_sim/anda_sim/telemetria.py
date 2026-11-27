"""Convenciones de sellos y publicación de métricas del simulador."""

import json

from std_msgs.msg import String


def publicar_json(editor, **datos):
    editor.publish(String(data=json.dumps(datos, allow_nan=False, separators=(',', ':'))))


def sello_ns(sello):
    return sello.sec * 10**9 + sello.nanosec
