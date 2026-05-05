import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose2D
from std_msgs.msg import Bool, Int32
import math

class JetsonNavigator(Node):
    def __init__(self):
        super().__init__('jetson_navigator')

        # --- PUBLISHERS ---
        # Sends relative movement commands to the PID Driver
        self.cmd_pub = self.create_publisher(Pose2D, '/cmd_relative_move', 10)
        # Sends FSM commands to the Teensy (e.g., pneumatics)
        self.fsm_pub = self.create_publisher(Int32, '/fsm_command', 10)

        # --- SUBSCRIBERS ---
        # Listens for the "Goal Reached" signal from the PID Driver
        self.status_sub = self.create_subscription(Bool, '/goal_reached', self.status_callback, 10)

        # --- MISSION STRATEGY ---
        # Define the mission here: (Relative X, Relative Y, Relative Theta, ActionToTake)
        # Action IDs: 0 = Do nothing, 10 = Grip On, 11 = Grip Off
        self.mission_plan = [
            (1.0, 0.0, 0.0, 10),           # Move 1m forward, then turn Gripper ON
            (0.0, 0.5, 0.0, 0),            # Strafe 0.5m left, do nothing
            (-1.0, 0.0, math.pi/2, 11)     # Move 1m backward, turn 90 deg, Gripper OFF
        ]
        
        self.current_step = 0
        self.waiting_for_driver = False

        # Start the mission 2 seconds after boot-up
        self.timer = self.create_timer(2.0, self.start_mission)
        self.timer_triggered = False

        self.get_logger().info("Co-Pilot Online. Preparing to start mission...")

    def trigger_pneumatic(self, command):
        """Helper function to send commands directly to the Teensy FSM"""
        if command != 0:
            msg = Int32()
            msg.data = command
            self.fsm_pub.publish(msg)
            self.get_logger().info(f"Triggered Hardware Action: {command}")

    def start_mission(self):
        """Fires exactly once to kick off the first movement"""
        if not self.timer_triggered:
            self.timer_triggered = True
            self.send_next_command()

    def status_callback(self, msg):
        """Triggered whenever the PID Driver says it finished moving."""
        if msg.data == True and self.waiting_for_driver:
            self.get_logger().info(f"Step {self.current_step + 1} Complete!")
            self.waiting_for_driver = False
            
            # 1. Execute the hardware action for the step we just finished
            action = self.mission_plan[self.current_step][3]
            self.trigger_pneumatic(action)
            
            # 2. Advance to the next step
            self.current_step += 1
            self.send_next_command()

    def send_next_command(self):
        """Reads the next step in the mission and sends it to the Driver."""
        if self.current_step >= len(self.mission_plan):
            self.get_logger().info("ALL MISSION STEPS COMPLETED! Standing by.")
            return

        x, y, theta, _ = self.mission_plan[self.current_step]
        
        # Create and send the Pose2D message to the Driver
        cmd = Pose2D()
        cmd.x = float(x)
        cmd.y = float(y)
        cmd.theta = float(theta)
        
        self.cmd_pub.publish(cmd)
        self.waiting_for_driver = True
        self.get_logger().info(f"Commanding Step {self.current_step + 1}: Move X:{x}, Y:{y}, Th:{theta}")

def main(args=None):
    rclpy.init(args=args)
    node = JetsonNavigator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Mission Aborted by User.")
        # Send an Emergency Stop (99) to the Teensy just in case
        msg = Int32()
        msg.data = 99
        node.fsm_pub.publish(msg)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()