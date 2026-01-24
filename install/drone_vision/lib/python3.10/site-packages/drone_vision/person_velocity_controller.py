#!/usr/bin/env python3
"""
Person Velocity Controller - Twist to Wrench Converter

Converts Twist commands to Wrench (force/torque) for gazebo_ros_force plugin.
Subscribes to /person/cmd_vel as Twist, republishes as Wrench on same topic.
"""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, Wrench

class PersonVelocityController(Node):
    def __init__(self):
        super().__init__('person_velocity_controller')
        
        # Subscribe to cmd_vel as Twist (from keyboard)
        self.twist_sub = self.create_subscription(
            Twist,
            '/person/cmd_vel_twist',  # Renamed to avoid conflict
            self.twist_callback,
            10)
        
        # Publish as Wrench (for gazebo_ros_force plugin)
        self.wrench_pub = self.create_publisher(
            Wrench,
            '/person/cmd_vel',  # Plugin subscribes to this as Wrench
            10)
        
        self.get_logger().info('Person Twist→Wrench converter started')
        
        # Force/torque scaling (much higher for gazebo_ros_force)
        self.force_scale = 500.0
        self.torque_scale = 100.0
        
    def twist_callback(self, msg):
        """Convert Twist to Wrench and publish"""
        wrench = Wrench()
        
        # Linear velocity → Force (in body frame - plugin handles this)
        wrench.force.x = msg.linear.x * self.force_scale
        wrench.force.y = msg.linear.y * self.force_scale
        wrench.force.z = msg.linear.z * self.force_scale
        
        # Angular velocity → Torque
        wrench.torque.x = msg.angular.x * self.torque_scale
        wrench.torque.y = msg.angular.y * self.torque_scale
        wrench.torque.z = msg.angular.z * self.torque_scale
        
        self.wrench_pub.publish(wrench)

def main(args=None):
    rclpy.init(args=args)
    
    try:
        controller = PersonVelocityController()
        rclpy.spin(controller)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
