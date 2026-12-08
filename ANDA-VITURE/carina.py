"""Lectura de inclinación absoluta a partir de la pose OpenGL de Carina."""

import ctypes as ct
import math
import os
from pathlib import Path


def pitch_degrees(w, x, y, z):
    norm_squared = w*w + x*x + y*y + z*z
    if not math.isfinite(norm_squared) or norm_squared < 0.01:
        return None
    # Componente Y del frente (0, 0, -1) rotado: negativo al mirar abajo.
    vertical = 2 * (w*x - y*z) / norm_squared
    return math.degrees(math.asin(max(-1.0, min(1.0, vertical))))


class Carina:
    def __init__(self):
        root = Path(os.environ.get("VITURE_SDK_ROOT",
                                   "/home/arduino/VITURE_XR_Glasses_SDK_for_Linux_arm64"))
        sdk = ct.CDLL(str(root / "aarch64/libglasses.so"))
        for name, result, args in (
            ("create", ct.c_void_p, [ct.c_int]),
            ("set_dof_type_carina", ct.c_int, [ct.c_void_p, ct.c_int]),
            ("initialize", ct.c_int, [ct.c_void_p, ct.c_void_p, ct.c_void_p]),
            ("start", ct.c_int, [ct.c_void_p]),
            ("get_gl_pose_carina", ct.c_int,
             [ct.c_void_p, ct.POINTER(ct.c_float), ct.c_double, ct.POINTER(ct.c_int)]),
            ("stop", ct.c_int, [ct.c_void_p]),
            ("shutdown", ct.c_int, [ct.c_void_p]),
            ("destroy", None, [ct.c_void_p]),
        ):
            function = getattr(sdk, "xr_device_provider_" + name)
            function.restype = result
            function.argtypes = args
            setattr(self, "_" + name, function)

        self.handle = self._create(0x1104)
        self.initialized = self.started = False
        if not self.handle:
            raise RuntimeError("No se pudo crear el lector Carina")
        try:
            self.check(self._set_dof_type_carina(self.handle, 0), "modo 3DoF")
            self.check(self._initialize(self.handle, None, None), "inicialización USB")
            self.initialized = True
            self.check(self._start(self.handle), "inicio del sensor")
            self.started = True
        except RuntimeError:
            self.close()
            raise
        self.pose = (ct.c_float * 7)()
        self.status = ct.c_int()

    @staticmethod
    def check(result, action):
        if result != 0:
            raise RuntimeError(f"Carina: error {result} en {action}")

    def pitch(self):
        result = self._get_gl_pose_carina(self.handle, self.pose, 0.0, ct.byref(self.status))
        if result or self.status.value:
            return None
        return pitch_degrees(*self.pose[3:])

    def close(self):
        if self.started:
            self._stop(self.handle)
        if self.initialized:
            self._shutdown(self.handle)
        self._destroy(self.handle)


if __name__ == "__main__":
    import time

    glasses = Carina()
    try:
        for _ in range(12):
            pitch = glasses.pitch()
            print("Pose pendiente" if pitch is None else f"Pitch {pitch:+.1f}°", flush=True)
            time.sleep(0.25)
    finally:
        glasses.close()
