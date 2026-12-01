import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    DurabilityPolicy,
    ReliabilityPolicy,
    HistoryPolicy,
)

from .modules.controller import Controller
from sim_interfaces.msg import CmdVel, RobotConfig

class ControllerNode(Node):
    tasks = ['straight_line', "circle"]

    def __init__(self):
        super().__init__('controller_node')
        
        # declaring and validating params
        self._declare_parameters()
        self._read_parameters()
        self._validate_parameters()
        
        
        # subscribe the robot config
        self.config_received = False
        transient_local_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,            # keep the last N messages
            depth=1,                                    # N = 1 -> only the latest
            reliability=ReliabilityPolicy.RELIABLE,     # required for transient_local
            durability=DurabilityPolicy.TRANSIENT_LOCAL # the important line
        )
        self.config_subscriber = self.create_subscription(
            RobotConfig,
            "/robot_config",
            self.config_callback,
            transient_local_qos
        )
        
        self.get_logger().info(f'wheelbase ')
        
        # cmd vel publisher
        self.publisher_ = self.create_publisher(
            CmdVel,
            "/cmd_vel",
            10
        )
        self.cmd_vel_msg = CmdVel()
        
        # controller class
        self.controller = Controller(
            logger_ = self.get_logger(),
            )
        
        # timer
        self.create_timer(
            1.0 / self.frequency,
            self.timer_callback
        )
        
        self.get_logger().info(f'Controller Node Stared with "{self.frequency}" Hz')
    
    def _declare_parameters(self):
        """Declare parameters so YAML and ROS command-line overrides work."""
        defaults = {
            "task": "straight_line",
            "frequency": 30,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

    def _read_parameters(self):
        """Read ROS parameters into named Python attributes."""
        get = lambda name: self.get_parameter(name).value

        self.task = get("task")
        self.frequency = get("frequency")

    def _validate_parameters(self):
        """Reject invalid physical, display, and noise parameters."""
        try: 
            if self.task not in ControllerNode.tasks:
                raise ValueError(f"{self.task} does not declare !")
            if self.frequency < 0 :
                raise ValueError(f'frequency can not be negaative value !')
        except Exception as e:
            self.get_logger().warn(f'Error : {e}')

    def config_callback(self, msg: RobotConfig):
        self.wheelbase = msg.wheelbase
        self.max_steer = msg.max_steer
        self.config_received = True

    def timer_callback(self):
        
        # wait until config recevie
        if self.config_received:
            self.controller.set_wheelbase(self.wheelbase)
        else:
            return 0.0, 0.0
        
        if self.task == 'circle':
            self.controller.run_circle()
        
        v, s = self.controller.get_output()
        self.cmd_vel_msg.linear_velocity = float(v)
        self.cmd_vel_msg.steering_angle = float(s)
        self.publisher_.publish(self.cmd_vel_msg)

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