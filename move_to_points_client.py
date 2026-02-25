"""
move_to_points_client.py

Nodo cliente de acción (Action Client) para el paquete turtle_multimode.
Este nodo envía automáticamente una lista de puntos al servidor de acción
y recibe feedback en tiempo real sobre el progreso de la trayectoria.
Demuestra la arquitectura completa cliente-servidor de ROS 2 Actions.

Paquete: turtle_multimode
Interfaz de acción: turtle_multimode_interfaces/action/MoveToPoints
"""

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import Point
from turtle_multimode_interfaces.action import MoveToPoints


class MoveToPointsClient(Node):
    def __init__(self):
        super().__init__('move_to_points_client')

        # Crear el cliente de acción conectado al mismo tópico que el servidor
        self._client = ActionClient(self, MoveToPoints, 'move_to_points')

    def send_goal(self):
        """
        Construye y envía el goal al servidor de acción.
        Espera a que el servidor esté disponible antes de enviar.
        """
        self.get_logger().info('Esperando al servidor...')
        # Bloquea hasta que el servidor de acción esté disponible
        self._client.wait_for_server()

        # Construir el goal con los puntos de la trayectoria
        goal = MoveToPoints.Goal()
        goal.tolerance = 0.3  # Distancia mínima para considerar un punto alcanzado
        goal.points = [
            Point(x=5.5, y=9.5, z=0.0),  # Punto 0
            Point(x=7.5, y=5.5, z=0.0),  # Punto 1
            Point(x=9.5, y=9.5, z=0.0),  # Punto 2
            Point(x=5.0, y=7.0, z=0.0),  # Punto 3
            Point(x=5.5, y=9.5, z=0.0),  # Punto 4 - regreso al inicio
        ]

        self.get_logger().info('Mandando goal al servidor...')

        # Enviar el goal de forma asíncrona con callback de feedback
        self._send_goal_future = self._client.send_goal_async(
            goal,
            feedback_callback=self.feedback_callback
        )
        # Registrar callback para cuando el servidor responda si acepta el goal
        self._send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        """
        Callback que se ejecuta cuando el servidor acepta o rechaza el goal.
        Si fue aceptado, espera el resultado final.
        """
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().info('Goal RECHAZADO por el servidor')
            return

        self.get_logger().info('Goal ACEPTADO! Tortuga en camino...')

        # Registrar callback para cuando llegue el resultado final
        self._result_future = goal_handle.get_result_async()
        self._result_future.add_done_callback(self.result_callback)

    def feedback_callback(self, feedback_msg):
        """
        Callback que se ejecuta cada vez que el servidor publica feedback.
        Muestra en tiempo real el punto actual y la posición de la tortuga.
        """
        fb = feedback_msg.feedback
        self.get_logger().info(
            f'Punto actual: {fb.current_point_index} | '
            f'Posicion: ({fb.current_position.x:.2f}, {fb.current_position.y:.2f})'
        )

    def result_callback(self, future):
        """
        Callback que se ejecuta cuando el servidor termina la trayectoria.
        Muestra el resultado final y cierra el nodo.
        """
        result = future.result().result
        self.get_logger().info(f'Resultado final: {result.message}')
        rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    client = MoveToPointsClient()
    client.send_goal()
    rclpy.spin(client)


if __name__ == '__main__':
    main()
