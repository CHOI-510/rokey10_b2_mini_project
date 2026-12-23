import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from mini_interfaces.msg import TargetObservation,ControlState
from mini_common.config import node_config,now,seconds
from mini_common.contracts import usable
from mini_common.ros_observation import from_msg
from mini_navigation.follow_math import follow_velocity

class Follow(Node):
    def __init__(self):
        super().__init__("mini_follow");self.cfg=node_config(self);t=self.cfg["topics"]
        self.obs=None;self.mode=None
        self.create_subscription(TargetObservation,t["local_observation"],self.update,10)
        self.create_subscription(ControlState,t["mode"],self.on_mode,10)
        self.pub=self.create_publisher(TwistStamped,t["follow_cmd"],10)
        self.create_timer(0.1,self.tick)
    def update(self,m):
        o=from_msg(m,"local",now(self))
        if o and (self.obs is None or o.stamp>self.obs.stamp):self.obs=o
    def on_mode(self,m):self.mode=m
    def tick(self):
        n=now(self);cmd=TwistStamped();cmd.header.stamp=self.get_clock().now().to_msg();cmd.header.frame_id=self.cfg["frames"]["base"]
        if self.mode and self.mode.enabled and self.mode.mode==ControlState.FOLLOW and 0<=n-seconds(self.mode.header.stamp)<=self.cfg["tracking"]["mode_timeout_sec"] and usable(self.obs,n,self.cfg):
            cmd.twist.linear.x,cmd.twist.angular.z=follow_velocity(self.obs.distance,self.obs.bearing,self.cfg)
        self.pub.publish(cmd)
def main():
    rclpy.init();node=Follow()
    try:rclpy.spin(node)
    finally:node.destroy_node();rclpy.shutdown()
