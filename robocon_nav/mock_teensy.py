import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import math
import time

class MockTeensy(Node):
    def __init__(self):
        super().__init__('mock_teensy')
        
        # Subscribe to the velocities the PID node is commanding
        self.cmd_sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_callback, 10)
        
        # Publish fake odometry back to the PID node
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        
        # Internal state (where the fake robot is)
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        
        # Current commanded speeds
        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0
        
        self.last_time = time.time()
        
        # Run the physics simulation at 50Hz
        self.timer = self.create_timer(0.02, self.simulate_physics)
        self.get_logger().info("Mock Teensy online! Ready to simulate movement.")

    def cmd_callback(self, msg):
        """Receive the requested speeds from the PID node."""
        self.vx = msg.linear.x
        self.vy = msg.linear.y
        self.wz = msg.angular.z

    def simulate_physics(self):
        """Calculate how far the robot moved based on the commanded speed."""
        current_time = time.time()
        dt = current_time - self.last_time
        self.last_time = current_time
        
        # Global coordinate integration (Mecanum kinematics)
        dx_global = (self.vx * math.cos(self.theta)) - (self.vy * math.sin(self.theta))
        dy_global = (self.vx * math.sin(self.theta)) + (self.vy * math.cos(self.theta))
        
        # Update fake position
        self.x += dx_global * dt
        self.y += dy_global * dt
        self.theta += self.wz * dt
        
        # Normalize theta
        while self.theta > math.pi: self.theta -= 2.0 * math.pi
        while self.theta < -math.pi: self.theta += 2.0 * math.pi
        
        # Publish the new fake odometry
        odom_msg = Odometry()
        odom_msg.pose.pose.position.x = self.x
        odom_msg.pose.pose.position.y = self.y
        
        # Convert Euler to Quaternion
        odom_msg.pose.pose.orientation.w = math.cos(self.theta * 0.5)
        odom_msg.pose.pose.orientation.z = math.sin(self.theta * 0.5)
        
        self.odom_pub.publish(odom_msg)

def main(args=None):
    rclpy.init(args=args)
    node = MockTeensy()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()