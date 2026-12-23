import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist,TwistStamped
from mini_interfaces.msg import ControlState
from mini_common.config import node_config,now,seconds
from mini_control.gate_math import gate_velocity

class Arbiter(Node):
    def __init__(self):
        super().__init__("mini_velocity_arbiter")
        self.cfg=node_config(self);t=self.cfg["topics"]
        self.hardware=self.declare_parameter("hardware_enabled",False).value
        self.stamped=t["hardware_stamped"] if self.hardware else True
        self.pub=self.create_publisher(TwistStamped if self.stamped else Twist,t["hardware_cmd"] if self.hardware else t["fake_cmd"],10)
        self.mode=0;self.epoch=None;self.mode_seen=-1e9;self.mode_stamp=0.;self.switch_stamp=0.;self.cmd={}
        self.create_subscription(ControlState,t["mode"],self.on_mode,10)
        self.create_subscription(TwistStamped if t["nav_stamped"] else Twist,t["nav_cmd"],lambda m:self.on_cmd(1,m),10)
        self.create_subscription(TwistStamped,t["follow_cmd"],lambda m:self.on_cmd(2,m),10)
        self.create_timer(0.05,self.tick)
        self.get_logger().warning("HARDWARE OUTPUT ENABLED" if self.hardware else "FAKE OUTPUT ONLY")
    def on_mode(self,m):
        n=now(self);stamp=seconds(m.header.stamp)
        if not 0<=n-stamp<=self.cfg["tracking"]["mode_timeout_sec"] or stamp<=self.mode_stamp:return
        mode=m.mode if m.enabled else 0
        if mode!=self.mode or m.epoch!=self.epoch:
            self.cmd.clear();self.switch_stamp=stamp
        self.mode=mode;self.epoch=m.epoch;self.mode_seen=time.monotonic();self.mode_stamp=stamp
    def on_cmd(self,mode,m):
        n=now(self)
        if mode!=self.mode:return
        if isinstance(m,TwistStamped):
            age=n-seconds(m.header.stamp)
            if not 0<=age<=self.cfg["tracking"]["command_timeout_sec"] or seconds(m.header.stamp)<self.switch_stamp:return
            m=m.twist
        self.cmd[mode]=((m.linear.x,m.angular.z),time.monotonic())
    def tick(self):
        n=time.monotonic()
        cmd,stamp=self.cmd.get(self.mode,(None,-1e9))
        v,w=gate_velocity(self.mode,n-self.mode_seen,cmd,n-stamp,self.cfg)
        self.output(v,w)
    def output(self,v,w):
        m=TwistStamped() if self.stamped else Twist()
        if self.stamped:m.header.stamp=self.get_clock().now().to_msg();m.header.frame_id=self.cfg["frames"]["base"]
        twist=m.twist if self.stamped else m;twist.linear.x=v;twist.angular.z=w;self.pub.publish(m)
def main():
    rclpy.init();node=Arbiter()
    try:rclpy.spin(node)
    finally:node.output(0.,0.);node.destroy_node();rclpy.shutdown()
