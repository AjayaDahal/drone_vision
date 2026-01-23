#!/usr/bin/env python3
"""
Keyboard Teleop Node for controlling the walking person in Gazebo

Controls:
  W/S: Forward/Backward
  A/D: Left/Right (rotation)
  Space: Stop
  Q: Quit
"""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import sys
import termios
import tty
import select

class KeyboardTeleopNode(Node):
    def __init__(self):
        super().__init__('keyboard_teleop_node')
        
        self.publisher = self.create_publisher(Twist, '/person/cmd_vel', 10)
        
        self.linear_speed = 1.0  # m/s
        self.angular_speed = 1.0  # rad/s
        
        self.get_logger().info("""
========================================
  PERSON KEYBOARD CONTROL
========================================
  W : Move Forward
  S : Move Backward
  A : Turn Left
  D : Turn Right
  SPACE : Stop
  Q : Quit
  
  +/- : Increase/Decrease Speed
========================================
        """)
        
        # Store terminal settings
        self.settings = termios.tcgetattr(sys.stdin)
        
    def get_key(self):
        """Get a single keypress from stdin"""
        tty.setraw(sys.stdin.fileno())
        select.select([sys.stdin], [], [], 0)
        key = sys.stdin.read(1)
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
        return key
    
    def run(self):
        """Main control loop"""
        try:
            while rclpy.ok():
                key = self.get_key()
                
                twist = Twist()
                
                if key == 'w' or key == 'W':
                    twist.linear.x = self.linear_speed
                    self.get_logger().info(f"Forward: {self.linear_speed:.2f} m/s")
                    
                elif key == 's' or key == 'S':
                    twist.linear.x = -self.linear_speed
                    self.get_logger().info(f"Backward: {self.linear_speed:.2f} m/s")
                    
                elif key == 'a' or key == 'A':
                    twist.angular.z = self.angular_speed
                    self.get_logger().info(f"Turn Left: {self.angular_speed:.2f} rad/s")
                    
                elif key == 'd' or key == 'D':
                    twist.angular.z = -self.angular_speed
                    self.get_logger().info(f"Turn Right: {self.angular_speed:.2f} rad/s")
                    
                elif key == ' ':
                    twist.linear.x = 0.0
                    twist.angular.z = 0.0
                    self.get_logger().info("STOP")
                    
                elif key == '+' or key == '=':
                    self.linear_speed = min(3.0, self.linear_speed + 0.1)
                    self.angular_speed = min(2.0, self.angular_speed + 0.1)
                    self.get_logger().info(f"Speed: {self.linear_speed:.2f} m/s")
                    continue
                    
                elif key == '-' or key == '_':
                    self.linear_speed = max(0.1, self.linear_speed - 0.1)
                    self.angular_speed = max(0.1, self.angular_speed - 0.1)
                    self.get_logger().info(f"Speed: {self.linear_speed:.2f} m/s")
                    continue
                    
                elif key == 'q' or key == 'Q':
                    self.get_logger().info("Quitting...")
                    break
                    
                else:
                    continue
                
                self.publisher.publish(twist)
                
        except Exception as e:
            self.get_logger().error(f"Error: {e}")
        finally:
            # Send stop command
            twist = Twist()
            self.publisher.publish(twist)
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)

def main(args=None):
    rclpy.init(args=args)
    node = KeyboardTeleopNode()
    
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
