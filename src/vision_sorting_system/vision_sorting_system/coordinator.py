import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from std_msgs.msg import String

class Coordinator(Node):
    def __init__(self):
        super().__init__('coordinator')
        
        self.subscription = self.create_subscription(
            Point,
            '/detected_object',
            self.object_callback,
            10)
            
        self.subscription_class = self.create_subscription(
            String,
            '/detected_class',
            self.class_callback,
            10)
            
        self.publisher_ = self.create_publisher(String, '/arm_command', 10)
        
        self.state = 'IDLE' # IDLE, DETECTED, SORTING
        self.object_location = None
        self.get_logger().info('Coordinator Node Started')

    def object_callback(self, msg):
        # Cache location
        self.object_location = msg

    def class_callback(self, msg):
        if self.state == 'IDLE':
            self.get_logger().info(f'Object identified as {msg.data}. Initiating sort.')
            
            if msg.data in ['red', 'green', 'blue']:
                self.state = 'SORTING'
                
                command_msg = String()
                command_msg.data = f'sort:{msg.data}'
                self.publisher_.publish(command_msg)
                
                # Wait longer for the full sequence (Hover+Pick+Hover+Place+Home ~ 11s)
                self.create_timer(12.0, self.reset_state)
            else:
                 self.get_logger().info(f'Ignoring class {msg.data}')

    def reset_state(self):
        self.state = 'IDLE'
        self.get_logger().info('Ready for next object.')

def main(args=None):
    rclpy.init(args=args)
    node = Coordinator()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
