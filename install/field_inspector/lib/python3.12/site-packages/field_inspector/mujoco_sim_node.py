import os
import mujoco
import mujoco.viewer
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image
from ament_index_python.packages import get_package_share_directory
import numpy as np

class MujocoSimNode(Node):
    def __init__(self):
        super().__init__('mujoco_sim_node')
        self.cmd_vel_sub = self.create_subscription(Twist, '/drone/cmd_vel', self.cmd_vel_cb, 10)
        self.odom_pub = self.create_publisher(Odometry, '/drone/odom', 10)
        self.img_pub = self.create_publisher(Image, '/drone/camera/image_raw', 10)
        
        self.target_vel = Twist()
        
        pkg_share = get_package_share_directory('field_inspector')
        world_path = os.path.join(pkg_share, 'models', 'skydio_x2', 'scene.xml')
        self.get_logger().info("Loading MuJoCo Sim2Real Bridge")
        
        self.model = mujoco.MjModel.from_xml_path(world_path)
        self.data = mujoco.MjData(self.model)
        self.viewer = mujoco.viewer.launch_passive(self.model, self.data)
        
        # Camera
        self.viewer.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        self.drone_body_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "x2")
        self.viewer.cam.trackbodyid = self.drone_body_id
        self.viewer.cam.distance = 15.0 
        self.renderer = mujoco.Renderer(self.model, height=480, width=640)
        
        self.sim_timer = self.create_timer(0.01, self.sim_step)
        self.cam_timer = self.create_timer(0.1, self.publish_camera)
        
    def cmd_vel_cb(self, msg):
        self.target_vel = msg
        
    def publish_camera(self):
        try:
            self.renderer.update_scene(self.data, camera="inspection_cam")
            pixels = self.renderer.render()
            msg = Image()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "inspection_cam"
            msg.height = 480
            msg.width = 640
            msg.encoding = "rgb8"
            msg.data = pixels.tobytes()
            self.img_pub.publish(msg)
        except Exception:
            pass

    def sim_step(self):
        try:
            qpos_adr = self.model.body_jntadr[self.drone_body_id]
            qvel_adr = self.model.jnt_dofadr[qpos_adr]
            
            # Simple physics thrust mocker
            err_vx = self.target_vel.linear.x - self.data.qvel[qvel_adr]
            err_vy = self.target_vel.linear.y - self.data.qvel[qvel_adr+1]
            err_vz = self.target_vel.linear.z - self.data.qvel[qvel_adr+2]
            
            mass = self.model.body_mass[self.drone_body_id]
            kp = 10.0
            
            self.data.qfrc_applied[qvel_adr] = kp * err_vx * mass
            self.data.qfrc_applied[qvel_adr+1] = kp * err_vy * mass
            self.data.qfrc_applied[qvel_adr+2] = kp * err_vz * mass + (mass * 9.81)
            
            mujoco.mj_step(self.model, self.data)
            self.viewer.sync()
            
            odom = Odometry()
            odom.header.stamp = self.get_clock().now().to_msg()
            odom.header.frame_id = "rtk_gps_sensor"
            
            # Sim2Real: Inject GPS Noise (Mocking standard GPS drift)
            drift_x = np.random.normal(0, 0.1) # low drift representing RTK
            drift_y = np.random.normal(0, 0.1)
            
            odom.pose.pose.position.x = float(self.data.qpos[qpos_adr]) + drift_x
            odom.pose.pose.position.y = float(self.data.qpos[qpos_adr+1]) + drift_y
            odom.pose.pose.position.z = float(self.data.qpos[qpos_adr+2])
            
            self.odom_pub.publish(odom)
        except Exception:
            pass

def main(args=None):
    rclpy.init(args=args)
    node = MujocoSimNode()
    rclpy.spin(node)
    node.viewer.close()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
