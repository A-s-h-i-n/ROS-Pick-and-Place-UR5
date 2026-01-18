import rclpy
from rclpy.node import Node
from gazebo_msgs.srv import SpawnEntity
from geometry_msgs.msg import Pose

class DemoSpawner(Node):
    def __init__(self):
        super().__init__('demo_spawner')
        self.client = self.create_client(SpawnEntity, '/spawn_entity')
        while not self.client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('service not available, waiting again...')
        self.get_logger().info('Spawn Entity service available')

    def spawn_cube(self, name, color, x, y):
        # SDF for a simple colored box
        sdf = f"""
        <?xml version='1.0'?>
        <sdf version='1.5'>
          <model name='{name}'>
            <static>false</static>
            <link name='link'>
              <inertial>
                <mass>0.1</mass>
              </inertial>
              <visual name='visual'>
                <geometry>
                  <box>
                    <size>0.05 0.05 0.05</size>
                  </box>
                </geometry>
                <material>
                  <ambient>{color}</ambient>
                  <diffuse>{color}</diffuse>
                </material>
              </visual>
              <collision name='collision'>
                <geometry>
                  <box>
                    <size>0.05 0.05 0.05</size>
                  </box>
                </geometry>
              </collision>
            </link>
          </model>
        </sdf>
        """
        request = SpawnEntity.Request()
        request.name = name
        request.xml = sdf
        request.initial_pose.position.x = float(x)
        request.initial_pose.position.y = float(y)
        request.initial_pose.position.z = 0.5 # Drop from height
        
        self.future = self.client.call_async(request)
        rclpy.spin_until_future_complete(self, self.future)
        if self.future.result() is not None:
             self.get_logger().info(f'Spawned {name}')
        else:
             self.get_logger().error(f'Failed to spawn {name}')

    def spawn_bin(self, name, x, y):
        # SDF for a flat "bin" marker
        sdf = f"""
        <?xml version='1.0'?>
        <sdf version='1.5'>
          <model name='{name}'>
            <static>true</static>
            <link name='link'>
              <visual name='visual'>
                <geometry>
                  <box>
                    <size>0.2 0.2 0.001</size>
                  </box>
                </geometry>
                <material>
                  <script>
                    <uri>file://media/materials/scripts/gazebo.material</uri>
                    <name>Gazebo/Grey</name>
                  </script>
                </material>
              </visual>
            </link>
          </model>
        </sdf>
        """
        request = SpawnEntity.Request()
        request.name = name
        request.xml = sdf
        request.initial_pose.position.x = float(x)
        request.initial_pose.position.y = float(y)
        request.initial_pose.position.z = 0.01 # Slightly above ground to avoid z-fighting
        
        self.future = self.client.call_async(request)
        rclpy.spin_until_future_complete(self, self.future)
        if self.future.result() is not None:
             self.get_logger().info(f'Spawned {name}')
        else:
             self.get_logger().error(f'Failed to spawn {name}')

def main(args=None):
    rclpy.init(args=args)
    spawner = DemoSpawner()
    
    # Spawn Cubes in front of robot (x > 0)
    # Robot is at 0,0. Camera at 0.5, 0, 1.0 looks at 0.5, 0
    spawner.spawn_cube('red_cube', '1 0 0 1', 0.4, -0.2)
    spawner.spawn_cube('green_cube', '0 1 0 1', 0.5, 0.0)
    spawner.spawn_cube('blue_cube', '0 0 1 1', 0.4, 0.2)

    # Spawn Bins (Zones)
    spawner.spawn_bin('bin_red', 0.3, -0.5)
    spawner.spawn_bin('bin_green', 0.5, -0.5)
    spawner.spawn_bin('bin_blue', 0.7, -0.5)

    spawner.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
