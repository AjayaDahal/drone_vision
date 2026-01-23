#!/usr/bin/env python3
"""
Test script to verify depth synchronization between RGB and Depth topics

This script subscribes to both RGB and Depth topics from Gazebo and
checks if they are properly synchronized using message_filters.
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import message_filters
import time

class DepthSyncTest(Node):
    def __init__(self):
        super().__init__('depth_sync_test')
        
        # Subscriptions with synchronization (same as tracker_node)
        self.rgb_sub = message_filters.Subscriber(self, Image, '/camera/preview')
        self.depth_sub = message_filters.Subscriber(self, Image, '/camera/depth/image_rect_raw')
        
        # Synchronize RGB and Depth frames
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [self.rgb_sub, self.depth_sub], 
            queue_size=10, 
            slop=0.1  # 100ms tolerance
        )
        self.sync.registerCallback(self.on_synced_frames)
        
        self.bridge = CvBridge()
        self.sync_count = 0
        self.last_rgb_time = None
        self.last_depth_time = None
        
        # Statistics
        self.start_time = time.time()
        self.rgb_count = 0
        self.depth_count = 0
        
        # Create separate subscribers to count individual messages
        self.rgb_counter = self.create_subscription(
            Image, '/camera/preview', self.count_rgb, 10
        )
        self.depth_counter = self.create_subscription(
            Image, '/camera/depth/image_rect_raw', self.count_depth, 10
        )
        
        # Timer for statistics
        self.timer = self.create_timer(2.0, self.print_stats)
        
        self.get_logger().info("Depth Sync Test Started")
        self.get_logger().info("Waiting for synchronized RGB+Depth frames...")
    
    def count_rgb(self, msg):
        """Count RGB messages"""
        self.rgb_count += 1
        self.last_rgb_time = msg.header.stamp
    
    def count_depth(self, msg):
        """Count depth messages"""
        self.depth_count += 1
        self.last_depth_time = msg.header.stamp
    
    def on_synced_frames(self, rgb_msg, depth_msg):
        """Receive synchronized RGB and Depth frames"""
        self.sync_count += 1
        
        # Calculate time difference
        rgb_time = rgb_msg.header.stamp.sec + rgb_msg.header.stamp.nanosec * 1e-9
        depth_time = depth_msg.header.stamp.sec + depth_msg.header.stamp.nanosec * 1e-9
        time_diff = abs(rgb_time - depth_time) * 1000  # Convert to ms
        
        if self.sync_count % 10 == 0:  # Log every 10th frame
            self.get_logger().info(
                f"Synced Frame #{self.sync_count}: "
                f"RGB={rgb_msg.width}x{rgb_msg.height}, "
                f"Depth={depth_msg.width}x{depth_msg.height}, "
                f"Time diff={time_diff:.2f}ms"
            )
        
        # Test depth value extraction
        try:
            depth_img = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding='passthrough')
            center_depth = depth_img[depth_img.shape[0]//2, depth_img.shape[1]//2]
            
            if self.sync_count % 10 == 0:
                self.get_logger().info(f"  Center depth value: {center_depth:.3f}m")
        except Exception as e:
            self.get_logger().error(f"Depth conversion error: {e}")
    
    def print_stats(self):
        """Print statistics"""
        elapsed = time.time() - self.start_time
        
        self.get_logger().info("=" * 50)
        self.get_logger().info(f"Statistics (after {elapsed:.1f}s):")
        self.get_logger().info(f"  RGB frames received: {self.rgb_count} ({self.rgb_count/elapsed:.1f} Hz)")
        self.get_logger().info(f"  Depth frames received: {self.depth_count} ({self.depth_count/elapsed:.1f} Hz)")
        self.get_logger().info(f"  Synchronized frames: {self.sync_count} ({self.sync_count/elapsed:.1f} Hz)")
        
        if self.rgb_count > 0 and self.depth_count > 0:
            sync_rate = (self.sync_count / min(self.rgb_count, self.depth_count)) * 100
            self.get_logger().info(f"  Sync success rate: {sync_rate:.1f}%")
        
        if self.last_rgb_time and self.last_depth_time:
            rgb_t = self.last_rgb_time.sec + self.last_rgb_time.nanosec * 1e-9
            depth_t = self.last_depth_time.sec + self.last_depth_time.nanosec * 1e-9
            diff = abs(rgb_t - depth_t) * 1000
            self.get_logger().info(f"  Latest timestamp diff: {diff:.2f}ms")
        
        self.get_logger().info("=" * 50)
        
        # Check if sync is working
        if elapsed > 10 and self.sync_count == 0:
            self.get_logger().error("❌ NO SYNCHRONIZED FRAMES! Check if both topics are publishing.")
        elif elapsed > 10 and self.sync_count > 0:
            self.get_logger().info("✅ Synchronization working correctly!")

def main(args=None):
    rclpy.init(args=args)
    node = DepthSyncTest()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Test stopped by user")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
