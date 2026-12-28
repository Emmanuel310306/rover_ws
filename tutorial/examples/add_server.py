"""add_server.py - a SERVICE server: someone asks "a + b = ?", it answers once.
(Topics = a stream of messages; a service = one question -> one answer.)

    terminal 1:  python3 ~/rover_ws/tutorial/examples/add_server.py
    terminal 2:  ros2 service call /add_two_ints example_interfaces/srv/AddTwoInts "{a: 2, b: 40}"
"""
import rclpy
from example_interfaces.srv import AddTwoInts  # request: a, b   response: sum
from rclpy.node import Node


class AddServer(Node):
    def __init__(self):
        super().__init__('add_server')
        self.create_service(AddTwoInts, 'add_two_ints', self.on_request)

    def on_request(self, request, response):
        response.sum = request.a + request.b
        self.get_logger().info(f'{request.a} + {request.b} = {response.sum}')
        return response


def main():
    rclpy.init()
    node = AddServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
