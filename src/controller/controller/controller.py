import rclpy
from rclpy.node import Node

from .modules.controller import Controller

class ControllerNode(Node):
    tasks = ['straight_line']

    def __init__(self):
        super().__init__('controller_node')
        
        # declaring and validating params
        self._declare_parameters()
        self._read_parameters()
        self._validate_parameters()
        
        
        
        self.controller = Controller()
        
        self.get_logger().info(f'Controller Node Started ! task -> {self.task}')
    
    def _declare_parameters(self):
        """Declare parameters so YAML and ROS command-line overrides work."""
        defaults = {
            "task": "straight_line",
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

    def _read_parameters(self):
        """Read ROS parameters into named Python attributes."""
        get = lambda name: self.get_parameter(name).value

        self.task = get("task")

    def _validate_parameters(self):
        """Reject invalid physical, display, and noise parameters."""
        positive_values = {
            "task": self.task,
        }
        try: 
            for name, value in positive_values.items():
                if value not in ControllerNode.tasks:
                    raise ValueError(f"{value} does not declare !")
        except:
            self.get_logger().warn(f'there are no valid parameters !')


def main(args=None):
    rclpy.init(args=args)

    controller_node = ControllerNode()

    try :
        rclpy.spin(controller_node)
    except KeyboardInterrupt:
        print("shuting down !")
    finally:
        controller_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()