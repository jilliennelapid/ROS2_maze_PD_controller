import rclpy
from rclpy.node import Node
from std_msgs.msg import String

class SpawnRobot(Node):
    def __init__(self):
        super().__init__('spawn_robot')

        self.declare_parameter("name", "default_robot")
        self.name = self.get_parameter("name").get_parameter_value().string_value

        timer_period = 0.5
        self.timer = self.create_timer(timer_period, self.send_name)

        self.publisher_ = self.create_publisher(String, '/roboSpawner', 10)

        self.send_name()

    def send_name(self):
        msg = String()
        msg.data = self.name
        self.publisher_.publish(msg)
        self.get_logger().info('Publishing %s to /roboSpawner' % msg.data)


def main(args=None):
    rclpy.init(args=args)
    robo_publisher = SpawnRobot()

    rclpy.spin(robo_publisher)
    robo_publisher.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
