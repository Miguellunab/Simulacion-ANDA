"""Nodo ROS 2 Jazzy de control y telemetría del visor ANDA."""

import json
import socket

import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float32, String
from std_srvs.srv import Trigger


def exchange(command):
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as connection:
        connection.settimeout(0.4)
        connection.connect("/control/control.sock")
        connection.sendall((command + "\n").encode())
        with connection.makefile("r") as stream:
            return json.load(stream)


class AndaNode(Node):
    def __init__(self):
        super().__init__("visor", namespace="/anda")
        self.status = self.create_publisher(String, "estado", 10)
        self.pitch = self.create_publisher(Float32, "inclinacion", 10)
        for name, command in (
            ("calibrar", "calibrar"), ("ver_camaras", "camaras on"),
            ("ocultar_camaras", "camaras off"), ("salir", "salir"),
        ):
            self.create_service(Trigger, name, self.callback(command))
        self.declare_parameter("altura_ocular", 1.65)
        self.add_on_set_parameters_callback(self.set_height)
        self.create_timer(0.25, self.publish_status)
        self.get_logger().info("Control listo en /anda. Servicios: calibrar, ver_camaras, ocultar_camaras, salir.")

    def callback(self, command):
        def handle(_request, response):
            try:
                result = exchange(command)
                response.success = result["ok"]
                response.message = result["mensaje"]
            except (OSError, ValueError) as error:
                response.success = False
                response.message = str(error)
            return response
        return handle

    def set_height(self, parameters):
        for parameter in parameters:
            if parameter.name == "altura_ocular":
                try:
                    result = exchange(f"altura {parameter.value}")
                    return SetParametersResult(successful=result["ok"], reason=result["mensaje"])
                except (OSError, ValueError) as error:
                    return SetParametersResult(successful=False, reason=str(error))
        return SetParametersResult(successful=True)

    def publish_status(self):
        try:
            state = exchange("estado")
        except (OSError, ValueError):
            return
        self.status.publish(String(data=json.dumps(state, ensure_ascii=False)))
        if state["inclinacion"] is not None:
            self.pitch.publish(Float32(data=state["inclinacion"]))


def main():
    rclpy.init()
    node = AndaNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
