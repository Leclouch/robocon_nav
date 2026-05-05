import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, Pose2D
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool
import math

class RelativePIDController(Node):
    def __init__(self):
        super().__init__('relative_pid_controller')

        # --- PUBLISHERS ---
        # Sends velocities to the Teensy
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        # Tells the High-Level Commander that the move is done
        self.status_pub = self.create_publisher(Bool, '/goal_reached', 10)

        # --- SUBSCRIBERS ---
        # Reads current position from Teensy
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        # Listens for relative commands (e.g., move 1m forward)
        self.cmd_sub = self.create_subscription(Pose2D, '/cmd_relative_move', self.cmd_callback, 10)

        # --- ROBOT STATE ---
        self.curr_x = 0.0
        self.curr_y = 0.0
        self.curr_theta = 0.0

        # --- TARGET STATE ---
        self.target_x = 0.0
        self.target_y = 0.0
        self.target_theta = 0.0
        self.is_moving = False

        # --- TUNING PARAMETERS ---
        self.Kp_pos = 1.5   # P-gain for translation
        self.Kp_ang = 2.0   # P-gain for rotation
        self.max_speed = 0.8 # m/s
        self.max_turn = 1.0  # rad/s

        # Control Loop running at 50Hz
        self.timer = self.create_timer(0.02, self.control_loop)
        self.get_logger().info("Relative PID Controller Active. Waiting for commands on /cmd_relative_move...")

    def euler_from_quaternion(self, x, y, z, w):
        t3 = +2.0 * (w * z + x * y)
        t4 = +1.0 - 2.0 * (y * y + z * z)
        return math.atan2(t3, t4)

    def odom_callback(self, msg):
        """Always keep track of where we currently are."""
        self.curr_x = msg.pose.pose.position.x
        self.curr_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.curr_theta = self.euler_from_quaternion(q.x, q.y, q.z, q.w)

    def cmd_callback(self, msg):
        """Triggered when a new relative movement command arrives."""
        # Convert the relative command (msg) into an ABSOLUTE world target
        # based on exactly where the robot is right now.
        
        # Math: Rotate the local X/Y request by the robot's current heading
        global_dx = (msg.x * math.cos(self.curr_theta)) - (msg.y * math.sin(self.curr_theta))
        global_dy = (msg.x * math.sin(self.curr_theta)) + (msg.y * math.cos(self.curr_theta))

        self.target_x = self.curr_x + global_dx
        self.target_y = self.curr_y + global_dy
        self.target_theta = self.curr_theta + msg.theta

        # Normalize the target angle
        while self.target_theta > math.pi: self.target_theta -= 2.0 * math.pi
        while self.target_theta < -math.pi: self.target_theta += 2.0 * math.pi

        self.is_moving = True
        self.get_logger().info(f"Received Relative Command! Calculated Absolute Target: ({self.target_x:.2f}, {self.target_y:.2f})")

    def control_loop(self):
        """Calculates velocities if we are supposed to be moving."""
        if not self.is_moving:
            return # Sit idle and let Teensy's Position Hold do its job

        # 1. Global Errors
        err_x = self.target_x - self.curr_x
        err_y = self.target_y - self.curr_y
        err_theta = self.target_theta - self.curr_theta

        while err_theta > math.pi: err_theta -= 2.0 * math.pi
        while err_theta < -math.pi: err_theta += 2.0 * math.pi

        # 2. Check for completion
        distance_error = math.hypot(err_x, err_y)
        if distance_error < 0.03 and abs(err_theta) < 0.05:
            # Stop the robot!
            self.cmd_vel_pub.publish(Twist())
            self.is_moving = False
            
            # Tell the Commander we finished
            msg = Bool()
            msg.data = True
            self.status_pub.publish(msg)
            
            self.get_logger().info("Goal Reached! Awaiting next command...")
            return

        # 3. Transform Global Error to Local (Robot) Frame
        local_err_x = err_x * math.cos(self.curr_theta) + err_y * math.sin(self.curr_theta)
        local_err_y = -err_x * math.sin(self.curr_theta) + err_y * math.cos(self.curr_theta)

        # 4. Calculate Velocities
        v_x = local_err_x * self.Kp_pos
        v_y = local_err_y * self.Kp_pos
        w_z = err_theta * self.Kp_ang

        # 5. Constrain Maximum Speeds
        v_magnitude = math.hypot(v_x, v_y)
        if v_magnitude > self.max_speed:
            v_x = (v_x / v_magnitude) * self.max_speed
            v_y = (v_y / v_magnitude) * self.max_speed
            
        w_z = max(min(w_z, self.max_turn), -self.max_turn)

        # 6. Send to Teensy
        twist = Twist()
        twist.linear.x = float(v_x)
        twist.linear.y = float(v_y)
        twist.angular.z = float(w_z)
        self.cmd_vel_pub.publish(twist)

def main(args=None):
    rclpy.init(args=args)
    node = RelativePIDController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Shutting down PID Controller.")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()