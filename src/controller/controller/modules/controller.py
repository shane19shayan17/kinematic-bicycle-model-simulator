from rclpy.impl.rcutils_logger import RcutilsLogger

class Controller():
    def __init__(self, *, logger_: RcutilsLogger):
        self.logger: RcutilsLogger = logger_
        
        self.linear_velocity : float = 0.0
        self.steering_angle : float = 0.0
        
        # cofigs
        self.wheelbase = 0.0
        self.max_steer = 0.0
        
        self.logger.info(f'controller class running ...')

    def set_wheelbase(self, w: float):
        self.wheelbase = w

    def run_sinosudial(self):
        pass
    
    def run_circle(self):
        self.logger.info(f'circle runing !')
    
    def get_output(self):
        return float(self.linear_velocity), float(self.steering_angle)