#!/usr/bin/env python3
"""
RoboMaster S1 Keyboard Teleoperation Node

Simple keyboard control for debugging and basic testing.
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

import sys
import select
import termios
import tty


class S1KeyboardTeleop(Node):
    """
    Simple keyboard teleoperation for S1 mobile robot.
    """
    
    def __init__(self):
        super().__init__('s1_keyboard_teleop')
        
        # Declare parameters
        self.declare_parameter('linear_step', 0.1)     # m/s increment
        self.declare_parameter('angular_step', 0.1)    # rad/s increment
        self.declare_parameter('max_linear_velocity', 2.0)
        self.declare_parameter('max_angular_velocity', 3.0)
        
        # Get parameters
        self.linear_step = self.get_parameter('linear_step').value
        self.angular_step = self.get_parameter('angular_step').value
        self.max_linear_vel = self.get_parameter('max_linear_velocity').value
        self.max_angular_vel = self.get_parameter('max_angular_velocity').value
        
        # Current velocities
        self.linear_x = 0.0
        self.linear_y = 0.0
        self.angular_z = 0.0
        
        # Create publisher
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        
        # Terminal settings for non-blocking input
        self.settings = termios.tcgetattr(sys.stdin)
        
        self.print_instructions()

    def print_instructions(self):
        """Print control instructions."""
        print("\n" + "="*50)
        print("RoboMaster S1 Keyboard Teleoperation")
        print("="*50)
        print("Controls:")
        print("  w/s: Forward/Backward")
        print("  a/d: Strafe Left/Right")
        print("  q/e: Rotate Left/Right")
        print("  space: Stop all motion")
        print("  x: Exit")
        print("="*50)
        print("Current speeds:")
        print(f"  Linear: {self.linear_x:.2f}, {self.linear_y:.2f} m/s")
        print(f"  Angular: {self.angular_z:.2f} rad/s")
        print("="*50)

    def get_key(self):
        """Get a single keypress."""
        tty.setraw(sys.stdin.fileno())
        select.select([sys.stdin], [], [], 0)
        key = sys.stdin.read(1)
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
        return key

    def process_key(self, key):
        """Process keyboard input."""
        cmd_vel = Twist()
        
        if key == 'w':
            self.linear_x = min(self.linear_x + self.linear_step, self.max_linear_vel)
        elif key == 's':
            self.linear_x = max(self.linear_x - self.linear_step, -self.max_linear_vel)
        elif key == 'a':
            self.linear_y = min(self.linear_y + self.linear_step, self.max_linear_vel)
        elif key == 'd':
            self.linear_y = max(self.linear_y - self.linear_step, -self.max_linear_vel)
        elif key == 'q':
            self.angular_z = min(self.angular_z + self.angular_step, self.max_angular_vel)
        elif key == 'e':
            self.angular_z = max(self.angular_z - self.angular_step, -self.max_angular_vel)
        elif key == ' ':
            # Stop
            self.linear_x = 0.0
            self.linear_y = 0.0
            self.angular_z = 0.0
        elif key == 'x':
            return False
        
        # Set command velocities
        cmd_vel.linear.x = self.linear_x
        cmd_vel.linear.y = self.linear_y
        cmd_vel.angular.z = self.angular_z
        
        # Publish command
        self.cmd_vel_pub.publish(cmd_vel)
        
        # Update display
        self.print_status()
        
        return True

    def print_status(self):
        """Print current status."""
        print(f"\rLinear: [{self.linear_x:6.2f}, {self.linear_y:6.2f}] Angular: [{self.angular_z:6.2f}]", end='', flush=True)

    def run(self):
        """Main run loop."""
        try:
            while rclpy.ok():
                key = self.get_key()
                if not self.process_key(key):
                    break
                    
                # Process ROS callbacks
                rclpy.spin_once(self, timeout_sec=0.01)
                
        except KeyboardInterrupt:
            pass
        finally:
            # Send stop command
            cmd_vel = Twist()
            self.cmd_vel_pub.publish(cmd_vel)
            print("\nStopping robot...")

    def __del__(self):
        """Cleanup terminal settings."""
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)


def main(args=None):
    """Main entry point."""
    rclpy.init(args=args)
    
    node = S1KeyboardTeleop()
    
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
