"""
control_tortuga.py

Nodo central de control para el paquete turtle_multimode.
Maneja tres modos de operación mediante servicios:
  - MANUAL: la tortuga no recibe comandos, el usuario la controla externamente
  - CIRCULO: la tortuga se mueve en círculo continuo
  - TRAYECTORIA: delega el control al Action Server move_to_points_server

Paquete: turtle_multimode
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from turtlesim.msg import Pose
from std_srvs.srv import SetBool
from enum import Enum


# Definición de los posibles estados del sistema
class Estados(Enum):
    MANUAL = 0
    CIRCULO = 1
    TRAYECTORIA = 2


class ControlTortuga(Node):
    def __init__(self):
        # Inicializa el nodo con el nombre 'control_tortuga_node'
        super().__init__('control_tortuga_node')

        # Estado actual del sistema, inicia en MANUAL
        self.modo_actual = Estados.MANUAL

        # Publisher que envía velocidades a la tortuga
        self.cmd_vel_pub = self.create_publisher(
            Twist,
            '/turtle1/cmd_vel',
            10
        )

        # Subscriber para obtener la posición actual de la tortuga
        self.pose_sub = self.create_subscription(
            Pose,
            '/turtle1/pose',
            self.pose_callback,
            10
        )

        # Servicio para activar/desactivar modo círculo
        # True → activa círculo | False → activa manual
        self.srv = self.create_service(
            SetBool,
            'activar_circulo',
            self.cambiar_modo_callback
        )

        # Timer que ejecuta el control_loop cada 0.1 segundos
        self.timer = self.create_timer(
            0.1,  # cada 100 ms
            self.control_loop
        )

        # Servicio para activar/desactivar modo trayectoria
        # True → activa trayectoria | False → activa manual
        self.srv_trayectoria = self.create_service(
            SetBool,
            'activar_trayectoria',
            self.activar_trayectoria_callback
        )

        # Variable para almacenar la última pose recibida
        self.pose_actual = None

        self.get_logger().info("Nodo de control iniciado en modo MANUAL")

    def pose_callback(self, msg):
        """Callback que guarda la pose actual de la tortuga."""
        self.pose_actual = msg

    def cambiar_modo_callback(self, request, response):
        """
        Callback del servicio /activar_circulo.
        Cambia entre modo MANUAL y modo CIRCULO.
        """
        if request.data:
            self.modo_actual = Estados.CIRCULO
            response.message = "Modo CIRCULO activado"
        else:
            self.modo_actual = Estados.MANUAL
            response.message = "Modo MANUAL activado"
        response.success = True
        self.get_logger().info(response.message)
        return response

    def activar_trayectoria_callback(self, request, response):
        """
        Callback del servicio /activar_trayectoria.
        Cambia entre modo TRAYECTORIA y modo MANUAL.
        En modo TRAYECTORIA el control lo realiza el Action Server.
        """
        if request.data:
            self.modo_actual = Estados.TRAYECTORIA
            response.message = "Modo TRAYECTORIA activado"
        else:
            self.modo_actual = Estados.MANUAL
            response.message = "Modo MANUAL activado"
        response.success = True
        self.get_logger().info(response.message)
        return response

    def control_loop(self):
        """
        Bucle de control que se ejecuta cada 100ms.
        En modo TRAYECTORIA no publica nada (el Action Server controla la tortuga).
        En modo MANUAL no publica nada (el control lo realiza teleop por teclado).
        En modo CIRCULO publica velocidad constante para el movimiento circular.
        """
        # En modo TRAYECTORIA no se publica nada
        if self.modo_actual == Estados.TRAYECTORIA:
            return

        # En modo MANUAL no se publica nada
        if self.modo_actual == Estados.MANUAL:
            return

        # En modo CIRCULO se genera un comando de velocidad constante
        msg = Twist()
        if self.modo_actual == Estados.CIRCULO:
            msg.linear.x = 2.0   # velocidad lineal
            msg.angular.z = 1.0  # velocidad angular
            self.cmd_vel_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ControlTortuga()
    rclpy.spin(node)  # Mantiene el nodo ejecutándose
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
