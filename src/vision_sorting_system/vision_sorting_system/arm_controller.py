import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from std_msgs.msg import String
from vision_sorting_interfaces.srv import Attach
import time
import threading
from tf2_ros import TransformListener, Buffer

class ArmController(Node):
    def __init__(self):
        super().__init__('arm_controller')
        
        self.publisher_ = self.create_publisher(JointTrajectory, '/joint_trajectory_controller/joint_trajectory', 10)
        
        # Link Attacher Client
        self.attach_client = self.create_client(Attach, '/attach')
        self.detach_client = self.create_client(Attach, '/detach')
        
        # TF Buffer for Coordinate Feedback
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        self.subscription = self.create_subscription(
            String,
            '/arm_command',
            self.command_callback,
            10)
            
        self.get_logger().info('Arm Controller Node Started')

        self.joint_names = [
            'shoulder_pan_joint',
            'shoulder_lift_joint',
            'elbow_joint',
            'wrist_1_joint',
            'wrist_2_joint',
            'wrist_3_joint'
        ]

        # Refined Poses (radians) - Attempting to lower the arm
        # Previous "Down" was clearly too high.
        # Adjusted "pick" poses to have deeper shoulder lift and elbow bend.
        
        self.poses = {
            'home': [0.0, -1.57, 0.0, -1.57, 0.0, 0.0],
            
            # Red (Right)
            'pick_hover_red': [-0.5, -1.57, -1.57, -1.57, 1.57, 0.0], 
            # Trying to reach LOWER: Shoulder -2.5 (back), Elbow -2.0 (bent down)
            'pick_red':       [-0.5, -2.5, -2.0, -0.5, 1.57, 0.0], 
            
            # Green (Center)
            'pick_hover_green': [0.0, -1.57, -1.57, -1.57, 1.57, 0.0],
            'pick_green':       [0.0, -2.5, -2.0, -0.5, 1.57, 0.0],
            
            # Blue (Left)
            'pick_hover_blue': [0.5, -1.57, -1.57, -1.57, 1.57, 0.0],
            'pick_blue':       [0.5, -2.5, -2.0, -0.5, 1.57, 0.0],

            # Bin Poses
            'place_bin_red':   [1.0, -1.57, -1.0, -1.57, 1.57, 0.0], 
            'place_bin_green': [1.57, -1.57, -1.0, -1.57, 1.57, 0.0], 
            'place_bin_blue':  [2.0, -1.57, -1.0, -1.57, 1.57, 0.0], 
        }
        
        self.lock = threading.Lock()
        self.busy = False

    def get_end_effector_pose(self):
        try:
            # Look up transform from base_link to tool0
            t = self.tf_buffer.lookup_transform('base_link', 'tool0', rclpy.time.Time())
            return (t.transform.translation.x, t.transform.translation.y, t.transform.translation.z)
        except Exception as e:
            self.get_logger().warn(f'Could not get transform: {e}')
            return (0.0, 0.0, 0.0)

    def command_callback(self, msg):
        command = msg.data
        self.get_logger().info(f'Received command: {command}')
        
        if self.busy:
             self.get_logger().warn('Arm is busy!')
             return

        if command.startswith('sort:'):
             color = command.split(':')[1]
             threading.Thread(target=self.execute_sort_sequence, args=(color,)).start()
        elif command in self.poses:
             threading.Thread(target=self.move_to_pose, args=(self.poses[command], 2.0)).start()
        else:
             self.get_logger().warn(f'Unknown command: {command}')

    def move_to_pose(self, joint_positions, duration=2.0):
        # Log Start Position
        start_pos = self.get_end_effector_pose()
        self.get_logger().info(f'Move Start. Current TCP: x={start_pos[0]:.2f}, y={start_pos[1]:.2f}, z={start_pos[2]:.2f}')
        
        traj_msg = JointTrajectory()
        traj_msg.joint_names = self.joint_names
        point = JointTrajectoryPoint()
        point.positions = joint_positions
        point.time_from_start.sec = int(duration)
        point.time_from_start.nanosec = int((duration - int(duration)) * 1e9)
        traj_msg.points.append(point)
        self.publisher_.publish(traj_msg)
        time.sleep(duration + 0.5) 
        
        # Log End Position
        end_pos = self.get_end_effector_pose()
        self.get_logger().info(f'Move Complete. Current TCP: x={end_pos[0]:.2f}, y={end_pos[1]:.2f}, z={end_pos[2]:.2f}')

    def attach_object(self, object_name):
        if not self.attach_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn('Attach service not available')
            return
            
        req = Attach.Request()
        req.model_name_1 = 'ur' 
        req.link_name_1 = 'wrist_3_link'
        req.model_name_2 = object_name
        req.link_name_2 = 'link' 
        
        self.attach_client.call_async(req)
        self.get_logger().info(f'Attached {object_name}')

    def detach_object(self, object_name):
        if not self.detach_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn('Detach service not available')
            return

        req = Attach.Request()
        req.model_name_1 = 'ur'
        req.link_name_1 = 'wrist_3_link'
        req.model_name_2 = object_name
        req.link_name_2 = 'link'
        
        self.detach_client.call_async(req)
        self.get_logger().info(f'Detached {object_name}')

    def execute_sort_sequence(self, color):
        with self.lock:
            self.busy = True
            try:
                self.get_logger().info(f'--- Starting Sort Sequence for {color} ---')
                start_pos = self.get_end_effector_pose()
                self.get_logger().info(f'Initial Position: x={start_pos[0]:.2f}, y={start_pos[1]:.2f}, z={start_pos[2]:.2f}')
                
                # Determine keys
                pick_hover = f'pick_hover_{color}'
                pick = f'pick_{color}'
                place = f'place_bin_{color}'
                object_name = f'{color}_cube' 
                
                if pick not in self.poses: 
                    self.get_logger().error(f'No poses for color {color}')
                    return

                # Sequence
                self.get_logger().info(f'[Step 1] Moving to Hover Position for {color}...')
                self.move_to_pose(self.poses[pick_hover], 3.0)
                
                self.get_logger().info(f'[Step 2] Lowering to Pick {color}...')
                self.move_to_pose(self.poses[pick], 3.0)
                time.sleep(1.0) 
                
                self.get_logger().info(f'[Step 3] Picking (Attaching) {color}...')
                self.attach_object(object_name)
                time.sleep(1.0)
                
                self.get_logger().info(f'[Step 4] Lifting {color}...')
                self.move_to_pose(self.poses[pick_hover], 3.0)
                
                self.get_logger().info(f'[Step 5] Moving to Bin {color}...')
                self.move_to_pose(self.poses[place], 4.0) 
                time.sleep(1.0) 
                
                self.get_logger().info(f'[Step 6] Placing (Detaching) {color}...')
                self.detach_object(object_name)
                time.sleep(1.0)
                
                self.get_logger().info(f'[Step 7] Returning Home...')
                self.move_to_pose(self.poses['home'], 3.0)
                
                final_pos = self.get_end_effector_pose()
                self.get_logger().info(f'Sort Sequence for {color} Complete. Final Position: x={final_pos[0]:.2f}, y={final_pos[1]:.2f}, z={final_pos[2]:.2f}')
                
            finally:
                self.busy = False

def main(args=None):
    rclpy.init(args=args)
    node = ArmController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
