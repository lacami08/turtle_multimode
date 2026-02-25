"""
move_to_points_server.py

Nodo servidor de acción (Action Server) para el paquete turtle_multimode.
Este nodo recibe una lista de puntos como goal y mueve la tortuga de turtlesim
a través de cada uno de ellos en orden, publicando feedback en tiempo real.
También soporta cancelación de la trayectoria en cualquier momento.

Paquete: turtle_multimode
Interfaz de acción: turtle_multimode_interfaces/action/MoveToPoints
"""

import math
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from geometry_msgs.msg import Twist
from turtlesim.msg import Pose
from turtle_multimode_interfaces.action import MoveToPoints


class MoveToPointsServer(Node):
    def __init__(self):
        super().__init__('move_to_points_server')

        # Crear el servidor de acción en el tópico 'move_to_points'
        # Se especifican callbacks para: ejecución, aceptación de goal y cancelación
        self._action_server = ActionServer(
            self,
            MoveToPoints,
            'move_to_points',
            self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback
        )

        # Publicador de velocidades para mover la tortuga
        self.cmd_vel_pub = self.create_publisher(
            Twist,
            '/turtle1/cmd_vel',
            10
        )

        # Suscripción a la pose actual de la tortuga
        self.pose_sub = self.create_subscription(
            Pose,
            '/turtle1/pose',
            self.pose_callback,
            10
        )

        # Variable que almacena la pose actual de la tortuga
        self.current_pose = Pose()

    def goal_callback(self, goal_request):
        """Callback que decide si aceptar o rechazar un goal entrante."""
        self.get_logger().info('Goal recibido, aceptando...')
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        """Callback que decide si aceptar una solicitud de cancelación."""
        self.get_logger().info('Solicitud de cancelación recibida')
        return CancelResponse.ACCEPT

    def pose_callback(self, msg):
        """Callback que actualiza la pose actual de la tortuga cada vez que cambia."""
        self.current_pose = msg

    def execute_callback(self, goal_handle):
        """
        Callback principal de ejecución del goal.
        Mueve la tortuga punto por punto usando control geométrico:
        primero gira hacia el objetivo, luego avanza hacia él.
        Verifica cancelación en cada iteración del control.
        """
        self.get_logger().info("Ejecutando trayectoria...")
        feedback_msg = MoveToPoints.Feedback()

        # Iterar sobre cada punto de la trayectoria
        for i, point in enumerate(goal_handle.request.points):
            self.get_logger().info(f"Moviendo al punto {i}: ({point.x}, {point.y})")
            distance = float('inf')

            # Bucle de control: se repite hasta llegar al punto dentro de la tolerancia
            while distance >= goal_handle.request.tolerance:

                # Verificar si el usuario solicitó cancelar la trayectoria
                if goal_handle.is_cancel_requested:
                    # Detener la tortuga inmediatamente
                    stop_msg = Twist()
                    self.cmd_vel_pub.publish(stop_msg)
                    goal_handle.canceled()
                    result = MoveToPoints.Result()
                    result.success = False
                    result.message = "Trayectoria cancelada por el usuario"
                    self.get_logger().info("Trayectoria cancelada")
                    return result

                # Procesar callbacks pendientes (actualiza la pose actual)
                rclpy.spin_once(self, timeout_sec=0.1)

                # Calcular distancia y ángulo hacia el punto objetivo
                dx = point.x - self.current_pose.x
                dy = point.y - self.current_pose.y
                distance = math.sqrt(dx**2 + dy**2)
                desired_theta = math.atan2(dy, dx)
                angle_error = desired_theta - self.current_pose.theta

                # Normalizar el error de ángulo entre -pi y pi
                angle_error = math.atan2(
                    math.sin(angle_error),
                    math.cos(angle_error)
                )

                twist = Twist()

                # Control geométrico: primero girar, luego avanzar
                if abs(angle_error) > 0.1:
                    # Si el error de ángulo es grande, solo girar
                    twist.linear.x = 0.0
                    twist.angular.z = 4.0 * angle_error
                else:
                    # Si ya está alineado, avanzar hacia el punto
                    twist.linear.x = min(2.0 * distance, 2.0)
                    twist.angular.z = 0.0

                # Publicar la velocidad calculada
                self.cmd_vel_pub.publish(twist)

                # Publicar feedback con el índice del punto actual y la posición
                feedback_msg.current_point_index = i
                feedback_msg.current_position.x = self.current_pose.x
                feedback_msg.current_position.y = self.current_pose.y
                feedback_msg.current_position.z = 0.0
                goal_handle.publish_feedback(feedback_msg)

            # Detener la tortuga completamente antes de pasar al siguiente punto
            stop_msg = Twist()
            self.cmd_vel_pub.publish(stop_msg)
            self.get_logger().info(f"Punto {i} alcanzado!")

        # Todos los puntos fueron alcanzados exitosamente
        goal_handle.succeed()
        result = MoveToPoints.Result()
        result.success = True
        result.message = "Todos los puntos alcanzados"
        self.get_logger().info("Todos los puntos alcanzados correctamente")
        return result


def main(args=None):
    rclpy.init(args=args)
    node = MoveToPointsServer()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
