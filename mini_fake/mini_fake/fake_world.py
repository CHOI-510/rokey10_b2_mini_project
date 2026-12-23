"""ROS fake world with real interfaces. A simulated position follows arbiter output; never hardware."""
import math,time,threading
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer,CancelResponse,GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import TwistStamped,Twist,TransformStamped
from tf2_ros import TransformBroadcaster
from mini_interfaces.msg import TargetObservation,ControlState
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from mini_fake.partition_fixture import fixture,local_visible,target_position,global_visible
from mini_common.config import node_config,now
from mini_common.geometry import quaternion_yaw
from mini_common.ros_metrics import MetricPublisher

def wrap(a):return math.atan2(math.sin(a),math.cos(a))
class FakeWorld(Node):
    def __init__(self):
        super().__init__("mini_fake_world");self.cfg=node_config(self);t=self.cfg["topics"]
        self.lock=threading.Lock();self.x=0.;self.y=0.;self.yaw=0.;self.v=0.;self.w=0.;self.last_cmd=0.;self.t0=time.monotonic()
        self.scenario=self.declare_parameter("scenario","partition_hidden").value
        self.partition=self.scenario.startswith("partition_")
        self.grid,start,_=fixture(self.partition,self.cfg["planning"]["clearance_m"]);self.metrics=MetricPublisher(self,self.cfg)
        self.x,self.y,self.yaw=start;self.enabled=False
        self.create_subscription(ControlState,t["mode"],self.on_mode,10)
        self.map_pub=self.create_publisher(OccupancyGrid,t["map"],QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(1.0,self.publish_map)
        self.create_subscription(TwistStamped,t["fake_cmd"],self.on_cmd,10)
        self.global_pub=self.create_publisher(TargetObservation,t["global_observation"],10)
        self.local_pub=self.create_publisher(TargetObservation,t["local_observation"],10)
        self.nav_pub=self.create_publisher(TwistStamped if t["nav_stamped"] else Twist,t["nav_cmd"],10)
        self.tf=TransformBroadcaster(self)
        self.action=ActionServer(self,NavigateToPose,t["nav_action"],execute_callback=self.execute,
          goal_callback=lambda _:GoalResponse.ACCEPT,cancel_callback=lambda _:CancelResponse.ACCEPT,callback_group=ReentrantCallbackGroup())
        self.create_timer(0.05,self.physics);self.create_timer(0.25,self.observe)
    def on_mode(self,m):
        if m.enabled and not self.enabled:self.t0=time.monotonic()
        self.enabled=m.enabled
    def publish_map(self):
        m=OccupancyGrid();m.header.stamp=self.get_clock().now().to_msg();m.header.frame_id=self.cfg["frames"]["map"]
        m.info.width=self.grid.width;m.info.height=self.grid.height;m.info.resolution=self.grid.resolution
        m.info.origin.position.x,m.info.origin.position.y=self.grid.origin[:2];m.info.origin.orientation.w=1.
        m.data=list(self.grid.data);self.map_pub.publish(m)
    def on_cmd(self,m):
        with self.lock:self.v=m.twist.linear.x;self.w=m.twist.angular.z;self.last_cmd=time.monotonic()
    def physics(self):
        with self.lock:
            if time.monotonic()-self.last_cmd>0.5:self.v=self.w=0.
            self.yaw=wrap(self.yaw+self.w*0.05)
            nx=self.x+self.v*math.cos(self.yaw)*0.05;ny=self.y+self.v*math.sin(self.yaw)*0.05
            if self.grid.line_free((self.x,self.y),(nx,ny),True):self.x,self.y=nx,ny
            tf=TransformStamped();tf.header.stamp=self.get_clock().now().to_msg();tf.header.frame_id=self.cfg["frames"]["map"];tf.child_frame_id=self.cfg["frames"]["base"]
            tf.transform.translation.x=self.x;tf.transform.translation.y=self.y;tf.transform.rotation.z=math.sin(self.yaw/2);tf.transform.rotation.w=math.cos(self.yaw/2)
        self.tf.sendTransform(tf)
    def observe(self):
        t=max(0.,time.monotonic()-self.t0) if self.enabled else 0.
        tx,ty=target_position(self.scenario,t) if self.partition else (1.4+min(max(t-10,0)*0.035,1.0),0.2)
        with self.lock:
            robot=(self.x,self.y,self.yaw);dx,dy=tx-self.x,ty-self.y;dist=math.hypot(dx,dy);bearing=wrap(math.atan2(dy,dx)-self.yaw)
        if self.partition:
            g=global_visible(self.scenario,(tx,ty),t)
            l=local_visible(self.grid,robot,(tx,ty))
        else:
            g=self.scenario not in ("local_only","lost") and not (self.scenario=="handoff" and t>25)
            l=self.scenario not in ("global_only","lost") and abs(bearing)<0.65 and (dist<1.1 or self.scenario=="local_only")
            if self.scenario=="loss_reacquire" and 8<t<15:g=l=False
        self.metrics.emit("fake_world","synthetic_target_truth","synthetic",pose=(tx,ty,0.))
        for source,seen,pub in (("global",g,self.global_pub),("local",l,self.local_pub)):
            m=TargetObservation();m.header.stamp=self.get_clock().now().to_msg();m.header.frame_id=self.cfg["frames"]["map" if source=="global" else "base"]
            m.source=source;m.class_name="rc_car";m.target_id=self.cfg["target_id"];m.detected=seen;m.confidence=0.95 if seen else 0.
            if seen and source=="global":m.position_valid=True;m.position.x=tx;m.position.y=ty
            if seen and source=="local":
                m.distance_valid=True;m.distance_m=dist;m.bearing_rad=bearing;m.depth_stamp=m.header.stamp
            pub.publish(m)
    def nav_cmd(self,v,w):
        stamped=self.cfg["topics"]["nav_stamped"];m=TwistStamped() if stamped else Twist()
        if stamped:m.header.stamp=self.get_clock().now().to_msg()
        twist=m.twist if stamped else m;twist.linear.x=v;twist.angular.z=w;self.nav_pub.publish(m)
    def execute(self,goal):
        p=goal.request.pose.pose;target_yaw=quaternion_yaw(p.orientation);start=time.monotonic()
        with self.lock:robot=(self.x,self.y)
        route=self.grid.route(robot,(p.position.x,p.position.y))
        if not route:
            self.nav_cmd(0.,0.);goal.abort();return NavigateToPose.Result()
        index=0
        while rclpy.ok() and time.monotonic()-start<120:
            if goal.is_cancel_requested:self.nav_cmd(0.,0.);goal.canceled();return NavigateToPose.Result()
            tx,ty=route[index]
            with self.lock:dx=tx-self.x;dy=ty-self.y;dist=math.hypot(dx,dy);yaw=self.yaw
            if dist<0.035 and index<len(route)-1:index+=1;continue
            error=wrap((math.atan2(dy,dx) if dist>0.035 else target_yaw)-yaw)
            if dist<0.035 and index==len(route)-1 and abs(error)<0.08:
                self.nav_cmd(0.,0.);goal.succeed();return NavigateToPose.Result()
            self.nav_cmd(min(0.10,dist*2) if dist>0.035 and abs(error)<0.20 else 0.,max(-0.4,min(0.4,error)))
            time.sleep(0.1)
        self.nav_cmd(0.,0.);goal.abort();return NavigateToPose.Result()

def main():
    rclpy.init();node=FakeWorld();executor=MultiThreadedExecutor(num_threads=4);executor.add_node(node)
    try:executor.spin()
    finally:executor.shutdown();node.destroy_node();rclpy.shutdown()
