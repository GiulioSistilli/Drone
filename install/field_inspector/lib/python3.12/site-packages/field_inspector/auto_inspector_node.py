import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool
import math
import time

class AutoInspectorNode(Node):
    def __init__(self):
        super().__init__('auto_inspector_node')
        self.odom_sub = self.create_subscription(Odometry, '/drone/odom', self.odom_cb, 10)
        
        # Sim2Real Safety: RC Radio Kill Switch Listener
        self.rc_safety_sub = self.create_subscription(Bool, '/drone/rc_override', self.rc_override_cb, 1)
        
        self.cmd_pub = self.create_publisher(Twist, '/drone/cmd_vel', 10)
        
        self.waypoints = self.generate_lawnmower_path()
        self.current_wp_idx = 0
        self.current_pos = None
        self.state = "SCHEDULED_WAIT"
        
        self.schedule_start_time = time.time()
        self.scheduled_delay = 5.0 
        self.rc_override_active = False
        
        self.control_timer = self.create_timer(0.1, self.control_loop)
        self.get_logger().info("Mission Planner Online. Safety protocols active.")

    def rc_override_cb(self, msg):
        if msg.data and not self.rc_override_active:
            self.rc_override_active = True
            self.state = "MANUAL_OVERRIDE"
            self.get_logger().warn("CRITICAL: RC OVERRIDE DETECTED! Handing control back to pilot!")
        elif not msg.data and self.rc_override_active:
            self.rc_override_active = False
            self.state = "SCHEDULED_WAIT" # Reset mission safely
            self.get_logger().info("RC Override Disengaged. Autonomous sequence standing by.")

    def generate_lawnmower_path(self):
        wps = []
        altitude, x_min, x_max, y_min, y_max, step_y = 30.0, -245, 245, -245, 245, 35
        direction = 1
        for y in range(y_min, y_max + 1, step_y):
            if direction == 1:
                wps.extend([(x_min, y, altitude), (x_max, y, altitude)])
            else:
                wps.extend([(x_max, y, altitude), (x_min, y, altitude)])
            direction *= -1
        return wps

    def odom_cb(self, msg):
        self.current_pos = msg.pose.pose.position

    def control_loop(self):
        if self.current_pos is None: return
        cmd = Twist()
        
        if self.state == "MANUAL_OVERRIDE":
            # During manual overriding, the node explicitly drops control commands
            # so the physical Pixhawk can accept RC stick inputs.
            return
            
        elif self.state == "SCHEDULED_WAIT":
            if time.time() - self.schedule_start_time > self.scheduled_delay:
                self.state = "TAKEOFF"
                self.get_logger().info("Initiating Takeoff.")
                
        elif self.state == "TAKEOFF":
            error_z = 30.0 - self.current_pos.z
            cmd.linear.z = 2.0 if error_z > 0 else -1.0
            if abs(error_z) < 1.0:
                self.state = "PATROL"
        
        elif self.state == "PATROL":
            if self.current_wp_idx >= len(self.waypoints):
                self.state = "RETURN_TO_HOME"
                return
            target = self.waypoints[self.current_wp_idx]
            dx, dy, dz = target[0]-self.current_pos.x, target[1]-self.current_pos.y, target[2]-self.current_pos.z
            
            if math.sqrt(dx**2 + dy**2) < 5.0:
                self.current_wp_idx += 1
                return
            cmd.linear.x, cmd.linear.y, cmd.linear.z = max(-10.0, min(10.0, dx*0.5)), max(-10.0, min(10.0, dy*0.5)), max(-2.0, min(2.0, dz*0.5))
            
        elif self.state == "RETURN_TO_HOME":
            dx, dy, dz = 0.0 - self.current_pos.x, 0.0 - self.current_pos.y, 30.0 - self.current_pos.z
            if math.sqrt(dx**2 + dy**2) < 2.0:
                self.state = "LANDING"
                return
            cmd.linear.x, cmd.linear.y, cmd.linear.z = max(-10.0, min(10.0, dx*0.5)), max(-10.0, min(10.0, dy*0.5)), max(-2.0, min(2.0, dz*0.5))
            
        elif self.state == "LANDING":
            if self.current_pos.z > 0.5:
                cmd.linear.z = -1.5
                cmd.linear.x = max(-2.0, min(2.0, (0.0 - self.current_pos.x) * 0.5))
                cmd.linear.y = max(-2.0, min(2.0, (0.0 - self.current_pos.y) * 0.5))
        
        self.cmd_pub.publish(cmd)

def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(AutoInspectorNode())
    rclpy.shutdown()

if __name__ == '__main__': main()
