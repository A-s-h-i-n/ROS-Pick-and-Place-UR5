import rclpy
from rclpy.node import Node
from vision_sorting_interfaces.srv import Attach
from gazebo_msgs.srv import SetEntityState, GetEntityState
import tf2_ros
import tf2_geometry_msgs
from geometry_msgs.msg import TransformStamped

class FakeGripper(Node):
    def __init__(self):
        super().__init__('fake_gripper')
        self.srv_attach = self.create_service(Attach, '/attach', self.attach_callback)
        self.srv_detach = self.create_service(Attach, '/detach', self.detach_callback)
        self.client_set_state = self.create_client(SetEntityState, '/set_entity_state')
        
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        
        self.attached_object = None
        self.timer = self.create_timer(0.02, self.update_loop) # 50Hz
        
        self.get_logger().info('Fake Gripper Service Ready')

    def attach_callback(self, request, response):
        self.attached_object = request.model_name_2
        self.get_logger().info(f'Attaching {self.attached_object} to {request.link_name_1}')
        response.success = True
        response.message = f'Attached {self.attached_object}'
        return response

    def detach_callback(self, request, response):
        self.get_logger().info(f'Detaching {self.attached_object}')
        self.attached_object = None
        response.success = True
        response.message = 'Detached'
        return response

    def update_loop(self):
        if self.attached_object:
            try:
                # Get the transform of the wrist/tool0
                # We want the object to be at the gripper tool frame.
                # Assuming 'tool0' or 'wrist_3_link' is the frame.
                # For UR5, 'tool0' is usually the end effector.
                trans = self.tf_buffer.lookup_transform('world', 'wrist_3_link', rclpy.time.Time())
                
                # Create a SetEntityState request
                req = SetEntityState.Request()
                req.state.name = self.attached_object
                req.state.pose.position.x = trans.transform.translation.x
                req.state.pose.position.y = trans.transform.translation.y
                req.state.pose.position.z = trans.transform.translation.z - 0.05 # Slight offset if needed
                req.state.pose.orientation = trans.transform.rotation
                req.state.reference_frame = 'world'
                
                # We call async but don't wait to avoid blocking the loop heavily, 
                # though strictly we should wait.
                self.client_set_state.call_async(req)
                
            except Exception as e:
                # self.get_logger().warn(f'TF Error: {e}')
                pass

def main(args=None):
    rclpy.init(args=args)
    node = FakeGripper()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
