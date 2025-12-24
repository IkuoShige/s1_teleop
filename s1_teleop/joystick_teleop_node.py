#!/usr/bin/env python3
"""
RoboMaster S1 Joystick Teleoperation Node

This node converts joystick input to cmd_vel commands for the RoboMaster S1 mobile robot.
Designed for mobile robot control without gimbal functionality.

Joystick Layout (Logitech F310 ACTUAL mapping):
- Axes mapping (CORRECTED):
  - 0: Left stick X-axis (left/right strafe)
  - 1: Left stick Y-axis (forward/backward) 
  - 2: Left trigger (LT) - NOT used for rotation!
  - 3: Right stick X-axis (rotation) - CORRECT axis for rotation
  - 4: Right stick Y-axis (camera/gimbal - not used)
  - 5: Right trigger (RT)

Control scheme matches embedded_joystick_control:
- Left stick X (axis 0) -> cmd_vel.linear.y (strafe)
- Left stick Y (axis 1) -> cmd_vel.linear.x (forward/backward, inverted)
- Right stick X (axis 3) -> cmd_vel.angular.z (rotation) - CORRECTED!
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

import math
from typing import Optional

from geometry_msgs.msg import Twist
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool


class S1JoystickTeleop(Node):
    """
    Joystick teleoperation node for RoboMaster S1 mobile robot.
    
    This node subscribes to joy messages and publishes cmd_vel commands.
    Features deadman switch, configurable speed scaling, and safety limits.
    """
    
    def __init__(self):
        super().__init__('s1_joystick_teleop')
        
        # Declare parameters - CORRECTED for Logitech F310 actual layout
        self.declare_parameter('axis_linear_x', 1)      # Left stick Y-axis (forward/backward)
        self.declare_parameter('axis_linear_y', 0)      # Left stick X-axis (left/right strafe) 
        self.declare_parameter('axis_angular_z', 3)     # Right stick X-axis (rotation) - CORRECTED from 2 to 3!
        self.declare_parameter('button_deadman', 5)     # Right bumper (RB)
        self.declare_parameter('button_turbo', 4)       # Left bumper (LB)
        self.declare_parameter('button_slow', 6)        # Back button
        self.declare_parameter('button_estop', 7)       # Start button
        
        # Speed parameters
        self.declare_parameter('max_linear_velocity', 2.0)    # m/s
        self.declare_parameter('max_angular_velocity', 3.0)   # rad/s
        self.declare_parameter('turbo_multiplier', 1.5)       # Turbo speed multiplier
        self.declare_parameter('slow_multiplier', 0.3)        # Slow speed multiplier
        self.declare_parameter('deadzone_threshold', 0.1)     # Joystick deadzone
        
        # Control parameters
        self.declare_parameter('cmd_vel_timeout', 0.2)        # seconds
        self.declare_parameter('publish_rate', 20.0)          # Hz

        # D-Pad parameters
        self.declare_parameter('axis_dpad_x', 6)              # D-pad horizontal axis
        self.declare_parameter('axis_dpad_y', 7)              # D-pad vertical axis
        self.declare_parameter('dpad_speed', 1.0)             # D-pad speed multiplier
        
        # Get parameters
        self.axis_linear_x = self.get_parameter('axis_linear_x').value
        self.axis_linear_y = self.get_parameter('axis_linear_y').value
        self.axis_angular_z = self.get_parameter('axis_angular_z').value
        self.button_deadman = self.get_parameter('button_deadman').value
        self.button_turbo = self.get_parameter('button_turbo').value
        self.button_slow = self.get_parameter('button_slow').value
        self.button_estop = self.get_parameter('button_estop').value
        
        self.max_linear_vel = self.get_parameter('max_linear_velocity').value
        self.max_angular_vel = self.get_parameter('max_angular_velocity').value
        self.turbo_multiplier = self.get_parameter('turbo_multiplier').value
        self.slow_multiplier = self.get_parameter('slow_multiplier').value
        self.deadzone = self.get_parameter('deadzone_threshold').value
        
        self.cmd_vel_timeout = self.get_parameter('cmd_vel_timeout').value
        self.publish_rate = self.get_parameter('publish_rate').value

        # D-Pad parameters
        self.axis_dpad_x = self.get_parameter('axis_dpad_x').value
        self.axis_dpad_y = self.get_parameter('axis_dpad_y').value
        self.dpad_speed = self.get_parameter('dpad_speed').value

        # Internal state
        self.last_joy_msg: Optional[Joy] = None
        self.emergency_stop = False
        self.deadman_pressed = False
        self.deadman_was_pressed = False  # Maintain for potential future edge logic
        
        # QoS profiles
        joy_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            depth=1
        )
        
        cmd_vel_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE, 
            depth=1
        )
        
        # Create subscribers
        self.joy_sub = self.create_subscription(
            Joy,
            'joy',
            self.joy_callback,
            joy_qos
        )
        
        # Create publishers
        self.cmd_vel_pub = self.create_publisher(
            Twist,
            'cmd_vel',
            cmd_vel_qos
        )
        
        self.estop_pub = self.create_publisher(
            Bool,
            'emergency_stop',
            10
        )
        
        # Create timer for periodic cmd_vel publishing
        timer_period = 1.0 / self.publish_rate
        self.timer = self.create_timer(timer_period, self.timer_callback)
        
        self.get_logger().info('S1 Joystick Teleoperation Node Started')
        self.get_logger().info('Controls (matching embedded_joystick_control):')
        self.get_logger().info(f'  Left stick X: Left/Right strafe (axis {self.axis_linear_y})')
        self.get_logger().info(f'  Left stick Y: Forward/Backward (axis {self.axis_linear_x}) - inverted for natural control')
        self.get_logger().info(f'  Right stick X: Rotation (axis {self.axis_angular_z})')
        self.get_logger().info(f'  Button {self.button_deadman}: Deadman switch (MUST HOLD to enable movement - Right Bumper RB)')
        self.get_logger().info(f'  Button {self.button_turbo}: Turbo mode')
        self.get_logger().info(f'  Button {self.button_slow}: Slow mode')
        self.get_logger().info(f'  Button {self.button_estop}: Emergency stop')
        self.get_logger().info('SAFETY: Robot will only move while the Right Bumper (deadman) is held and sticks are moved')

    def joy_callback(self, msg: Joy):
        """Handle incoming joystick messages."""
        self.last_joy_msg = msg
        
        # Debug: Log joystick values only when button is pressed (reduce spam)
        if any(msg.buttons):
            self.get_logger().info(f'Joy axes: {[f"{i}:{v:.3f}" for i, v in enumerate(msg.axes)]}')
            self.get_logger().info(f'Joy buttons: {[f"{i}:{v}" for i, v in enumerate(msg.buttons) if v]}')
        
        # Check for emergency stop button
        if len(msg.buttons) > self.button_estop and msg.buttons[self.button_estop]:
            if not self.emergency_stop:
                self.emergency_stop = True
                self.get_logger().warn('Emergency stop activated!')
                estop_msg = Bool()
                estop_msg.data = True
                self.estop_pub.publish(estop_msg)
                
        # Check for deadman switch
        previous_state = self.deadman_pressed
        if len(msg.buttons) > self.button_deadman:
            self.deadman_pressed = bool(msg.buttons[self.button_deadman])
            if self.deadman_pressed and not previous_state:
                self.get_logger().info('Deadman switch pressed')
            elif not self.deadman_pressed and previous_state:
                self.get_logger().info('Deadman switch released - stopping robot')
                if not self.emergency_stop:
                    self.publish_stop_command()
        
        # IMPORTANT: keep previous == current so timer loop is not blocked waiting for repeated Joy messages
        self.deadman_was_pressed = self.deadman_pressed

    def timer_callback(self):
        """Periodic timer callback to publish cmd_vel."""
        if not self.last_joy_msg:
            return
        
        if self.emergency_stop:
            self.publish_stop_command()
            return
        
        if not self.deadman_pressed:
            self.publish_stop_command()
            return
        
        # Process joystick input directly (remove unnecessary first-cycle stop)
        cmd_vel = self.process_joystick_input(self.last_joy_msg)
        
        if (abs(cmd_vel.linear.x) < 0.001 and 
            abs(cmd_vel.linear.y) < 0.001 and 
            abs(cmd_vel.angular.z) < 0.001):
            self.publish_stop_command()
            self.get_logger().debug('All velocities near zero - sending stop command')
        else:
            self.cmd_vel_pub.publish(cmd_vel)
            self.get_logger().debug(f'Publishing cmd_vel: x={cmd_vel.linear.x:.3f}, y={cmd_vel.linear.y:.3f}, z={cmd_vel.angular.z:.3f}')
        
        # Update edge tracking (currently identical, placeholder for future enhancements)
        self.deadman_was_pressed = self.deadman_pressed

    def process_joystick_input(self, joy_msg: Joy) -> Twist:
        """Convert joystick input to Twist command - matching embedded_joystick_control."""
        cmd_vel = Twist()
        
        # SAFETY: Only process input if deadman button is pressed
        if not self.deadman_pressed:
            self.get_logger().debug('Deadman button not pressed - stopping')
            return cmd_vel  # Return zero velocity
        
        # Extract axis values with bounds checking - matching embedded_joystick_control layout
        linear_x_raw = 0.0  # Forward/backward (from left stick Y)
        linear_y_raw = 0.0  # Left/right strafe (from left stick X)
        angular_z_raw = 0.0 # Rotation (from right stick X)
        
        if len(joy_msg.axes) > self.axis_linear_x:
            linear_x_raw = joy_msg.axes[self.axis_linear_x]
            
        if len(joy_msg.axes) > self.axis_linear_y:
            linear_y_raw = joy_msg.axes[self.axis_linear_y]
            
        if len(joy_msg.axes) > self.axis_angular_z:
            angular_z_raw = joy_msg.axes[self.axis_angular_z]

        # Read D-pad axes (discrete: -1.0, 0.0, or 1.0)
        dpad_x = 0.0  # Left/Right
        dpad_y = 0.0  # Up/Down (forward/backward)
        if len(joy_msg.axes) > self.axis_dpad_x:
            dpad_x = joy_msg.axes[self.axis_dpad_x]
        if len(joy_msg.axes) > self.axis_dpad_y:
            dpad_y = joy_msg.axes[self.axis_dpad_y]

        # SAFETY: Verify we're not accidentally using trigger axes (2 or 5)
        #if self.axis_angular_z == 2 or self.axis_angular_z == 5:
        #    self.get_logger().warn(f'WARNING: axis_angular_z is set to {self.axis_angular_z} which is typically a trigger axis!')
        #    angular_z_raw = 0.0  # Force to zero for safety
            
        # Debug: Log raw axis values
        self.get_logger().debug(f'Raw axes - Linear X (fwd/back):{linear_x_raw:.3f}, Linear Y (strafe):{linear_y_raw:.3f}, Angular Z (rot):{angular_z_raw:.3f}')
        
        # Apply deadzone
        linear_x_deadzone = self.apply_deadzone(linear_x_raw)
        linear_y_deadzone = self.apply_deadzone(linear_y_raw)
        angular_z_deadzone = self.apply_deadzone(angular_z_raw)
        
        # Apply ROS REP-103 coordinate convention:
        # - Left stick X → vy (stick left = positive Y = robot moves left)
        # - Left stick Y → vx (stick forward = positive X = robot moves forward)
        # - Right stick X → vz (stick left = positive Z = robot rotates CCW)
        
        # Determine speed multiplier
        speed_multiplier = 1.0
        
        # Check for turbo mode
        if (len(joy_msg.buttons) > self.button_turbo and 
            joy_msg.buttons[self.button_turbo]):
            speed_multiplier = self.turbo_multiplier
            
        # Check for slow mode
        elif (len(joy_msg.buttons) > self.button_slow and 
              joy_msg.buttons[self.button_slow]):
            speed_multiplier = self.slow_multiplier
        
        # Apply scaling and limits with embedded_joystick_control conventions
        # D-pad overrides analog stick when pressed (discrete input for precise control)

        # Linear X: Forward/backward
        if abs(dpad_y) > 0.5:
            # D-pad up/down pressed - use discrete value for immediate response
            cmd_vel.linear.x = dpad_y * self.max_linear_vel * self.dpad_speed * speed_multiplier
        elif abs(linear_x_deadzone) < 0.001:
            cmd_vel.linear.x = 0.0
        else:
            # Analog stick - REVERSED sign (positive stick forward = positive cmd_vel)
            cmd_vel.linear.x = self.clamp(
                linear_x_deadzone * self.max_linear_vel * speed_multiplier,
                -self.max_linear_vel * speed_multiplier,
                self.max_linear_vel * speed_multiplier
            )

        # Linear Y: Left/right strafe (ROS convention: Y+ = left)
        if abs(dpad_x) > 0.5:
            # D-pad left/right pressed - use discrete value for immediate response
            cmd_vel.linear.y = dpad_x * self.max_linear_vel * self.dpad_speed * speed_multiplier
        elif abs(linear_y_deadzone) < 0.001:
            cmd_vel.linear.y = 0.0
        else:
            # Analog stick (stick left = positive Y = robot moves left)
            cmd_vel.linear.y = self.clamp(
                linear_y_deadzone * self.max_linear_vel * speed_multiplier,
                -self.max_linear_vel * speed_multiplier,
                self.max_linear_vel * speed_multiplier
            )
        
        # Angular Z: Rotation (ROS convention: Z+ = counter-clockwise)
        if abs(angular_z_deadzone) < 0.001:
            cmd_vel.angular.z = 0.0
        else:
            # Stick left = positive Z = robot rotates counter-clockwise (left)
            cmd_vel.angular.z = self.clamp(
                angular_z_deadzone * self.max_angular_vel * speed_multiplier,
                -self.max_angular_vel * speed_multiplier,
                self.max_angular_vel * speed_multiplier
            )
        
        # Log processed values for debugging
        self.get_logger().debug(f'Processed cmd_vel - x:{cmd_vel.linear.x:.3f}, y:{cmd_vel.linear.y:.3f}, z:{cmd_vel.angular.z:.3f}')
        
        return cmd_vel

    def apply_deadzone(self, value: float) -> float:
        """Apply deadzone to joystick input with strict zero handling."""
        if abs(value) < self.deadzone:
            return 0.0  # Always return exactly 0.0 for values within deadzone
        
        # Scale to remove deadzone effect
        if value > 0:
            scaled = (value - self.deadzone) / (1.0 - self.deadzone)
        else:
            scaled = (value + self.deadzone) / (1.0 - self.deadzone)
            
        # Additional safety: ensure very small values are exactly zero
        if abs(scaled) < 0.001:
            return 0.0
            
        return scaled

    def clamp(self, value: float, min_val: float, max_val: float) -> float:
        """Clamp value between min and max."""
        return max(min_val, min(value, max_val))

    def publish_stop_command(self):
        """Publish a stop command (all velocities zero)."""
        cmd_vel = Twist()
        # All fields default to 0.0
        self.cmd_vel_pub.publish(cmd_vel)

    def reset_emergency_stop(self):
        """Reset emergency stop state (call via service or topic)."""
        self.emergency_stop = False
        self.get_logger().info('Emergency stop reset')
        estop_msg = Bool()
        estop_msg.data = False
        self.estop_pub.publish(estop_msg)


def main(args=None):
    """Main entry point."""
    rclpy.init(args=args)
    
    try:
        node = S1JoystickTeleop()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
