import math
import time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer,TransformListener,TransformException
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from std_srvs.srv import Trigger
from mini_interfaces.msg import TargetObservation,TargetEstimate,MissionState,ControlState,HealthState,SearchState
from mini_interfaces.srv import SetTrackingMode
from mini_common.config import node_config,load,now
from mini_common.ros_metrics import MetricPublisher
from mini_common.contracts import fresh,usable
from mini_common.geometry import quaternion_yaw,to_map
from mini_common.static_grid import StaticGrid
from mini_control.mission_fsm import MissionFSM,HOLD,NAV2,FOLLOW,Decision
from mini_control.target_manager import TargetManager
from mini_control.goal_manager import GoalManager
from mini_tracking.ctrv import MotionHistory
from mini_control.adapters.nav2_client import Nav2Client

class Controller(Node):
    def __init__(self):
        super().__init__("mini_controller")
        self.cfg=node_config(self);t=self.cfg["topics"];self.tr=self.cfg["tracking"]
        search_path=self.declare_parameter("search_file",str(Path(self.get_parameter("config_file").value).with_name("search.yaml"))).value
        self.search_cfg=load(search_path);self.history=MotionHistory(self.search_cfg);self.metrics=MetricPublisher(self,self.cfg)
        self.fsm=MissionFSM(self.cfg,self.search_cfg);self.search=self.fsm.search;self.grid=None;self.target=TargetManager();self.goals=GoalManager(self.cfg);self.nav=Nav2Client(self,self.cfg,self.metrics)
        self.buffer=Buffer();self.listener=TransformListener(self.buffer,self)
        self.mode=HOLD;self.epoch=0;self.hold_until=0.;self.last_state=None;self.nav_tag=None
        self.cancel_since=None;self.fault=False
        for source in ("global","local"):
            self.create_subscription(TargetObservation,t[source+"_observation"],lambda m,s=source:self.target.update(m,s,now(self)),10)
        self.pm=self.create_publisher(MissionState,t["mission"],10)
        self.pc=self.create_publisher(ControlState,t["mode"],10)
        self.pe=self.create_publisher(TargetEstimate,t["estimate"],10)
        self.ph=self.create_publisher(HealthState,t["health"],10)
        self.ps=self.create_publisher(SearchState,t["search_state"],10)
        qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL if self.cfg["planning"]["map_transient_local"] else DurabilityPolicy.VOLATILE)
        self.create_subscription(OccupancyGrid,t["map"],self.on_map,qos)
        self.create_service(Trigger,t["start"],self.start)
        self.create_service(Trigger,t["stop"],self.stop)
        self.create_service(SetTrackingMode,t["set_tracking"],self.set_tracking)
        self.create_timer(0.1,self.tick)
    def start(self,req,res):
        res.success=not self.fault
        if res.success and not self.fsm.enabled:
            self.history.clear();self.fsm.reset();self.fsm.enabled=True;self.goals.reset()
        res.message="tracking enabled" if res.success else "fault latched; inspect and restart controller"
        return res
    def stop(self,req,res):
        self.fsm.reset();self.history.clear();self.nav.cancel();self.goals.reset()
        self.set_mode(HOLD,now(self));self.publish_mode("operator stop")
        res.success=True;res.message="tracking disabled";return res
    def set_tracking(self,req,res):
        return self.start(req,res) if req.enabled else self.stop(req,res)
    def on_map(self,msg):
        try:
            if msg.header.frame_id!=self.cfg["frames"]["map"]:raise ValueError("map frame mismatch")
            p=msg.info.origin.position;q=msg.info.origin.orientation
            origin=(p.x,p.y,quaternion_yaw(q))
            data=tuple(msg.data)
            if self.grid and (self.grid.width,self.grid.height,self.grid.resolution,self.grid.origin,self.grid.data)==(msg.info.width,msg.info.height,msg.info.resolution,origin,data):return
            self.grid=StaticGrid(msg.info.width,msg.info.height,msg.info.resolution,origin,data,self.cfg["planning"]["clearance_m"],self.cfg["planning"]["occupied_threshold"])
            # A changed map must invalidate any active scan plan or Nav2 goal.
            self.search.clear();self.nav.cancel();self.set_mode(HOLD,now(self))
        except (ValueError,TypeError) as exc:
            self.grid=None;self.search.clear();self.nav.cancel();self.set_mode(HOLD,now(self))
            self.get_logger().error(f"map rejected: {exc}")
    def robot_pose(self,n,stamp=None):
        try:
            query=Time() if stamp is None else Time(nanoseconds=int(stamp*1e9),clock_type=self.get_clock().clock_type)
            tf=self.buffer.lookup_transform(self.cfg["frames"]["map"],self.cfg["frames"]["base"],query)
            ts=tf.header.stamp.sec+tf.header.stamp.nanosec*1e-9
            ref=n if stamp is None else stamp
            if abs(ref-ts)>self.tr["pose_timeout_sec"]:return None
            p=tf.transform.translation;q=tf.transform.rotation
            return p.x,p.y,quaternion_yaw(q)
        except (TransformException,ValueError):return None
    def set_mode(self,m,n):
        if m!=self.mode:
            self.mode=m;self.epoch+=1
            if m==HOLD:self.hold_until=n+self.tr["switch_hold_sec"]
    def publish_mode(self,reason):
        m=ControlState();m.header.stamp=self.get_clock().now().to_msg()
        m.mode=self.mode;m.epoch=self.epoch;m.enabled=self.fsm.enabled and not self.fault
        m.reason=reason;self.pc.publish(m)
    def tick(self):
        started=time.monotonic();n=now(self);g=self.target.samples["global"];l=self.target.samples["local"];pose=self.robot_pose(n)
        if self.nav.error:self.fault=True
        local_ok=usable(l,n,self.cfg);global_ok=usable(g,n,self.cfg)
        local_xy=None
        if local_ok:
            lp=self.robot_pose(n,l.stamp)
            if lp:local_xy=to_map(lp,l.distance,l.bearing)
        completed=self.nav.completed;self.nav.completed=None
        if completed:
            if completed[0].startswith("search:"):self.search.arrived(n,completed[1],completed[0])
            self.set_mode(HOLD,n)
        d=self.fsm.step(n,g,l,pose,self.nav.ready,self.fault,self.grid,self.history.predict(n),local_xy)
        selected=None;xy=None
        if d.source=="local" and local_ok:selected=l;xy=local_xy
        elif d.source=="global" and global_ok:selected=g;xy=g.position
        if selected and xy:self.history.add(selected.stamp,*xy,selected.source)
        tag=d.tag or "approach"
        # Need fresh goal and single outstanding action. Cancel and await terminal result before mode switch.
        replace=d.mode==NAV2 and self.nav.active and (tag!=self.nav_tag or (tag=="approach" and self.goals.should_send(d.goal,n,True)))
        if self.nav.active and (d.mode!=NAV2 or replace or self.nav.cancel_requested):
            self.nav.cancel()
            if self.cancel_since is None:self.cancel_since=n
            if n-self.cancel_since>5.0:self.fault=True
            self.set_mode(HOLD,n)
        elif self.nav.active:
            self.set_mode(NAV2 if self.nav.handle is not None else HOLD,n)
        else:
            self.cancel_since=None
            if d.mode!=self.mode and self.mode!=HOLD:self.set_mode(HOLD,n)
            elif n>=self.hold_until:
                if d.mode==NAV2:
                    if self.goals.should_send(d.goal,n,False) or tag.startswith("search:"):
                        if self.nav.send(d.goal,tag):
                            self.goals.mark(d.goal,n);self.nav_tag=tag;self.set_mode(HOLD,n)
                    else:self.set_mode(HOLD,n)
                else:self.set_mode(d.mode,n)
        if self.fault:self.set_mode(HOLD,n);d=Decision("FAULT",HOLD,reason=self.nav.error or "cancel timeout")
        self.publish_mode(d.reason)
        state=(d.state,self.mode,d.reason)
        if state!=self.last_state:
            self.get_logger().info(str(state));self.last_state=state
        stamp=self.get_clock().now().to_msg()
        m=MissionState();m.header.stamp=stamp;m.state=d.state;m.reason=d.reason;m.tracking_enabled=self.fsm.enabled;m.target_id=self.cfg["target_id"];self.pm.publish(m)
        h=HealthState();h.header.stamp=stamp;h.global_fresh=fresh(g,n,self.tr["global"]["timeout_sec"]);h.local_fresh=fresh(l,n,self.tr["local"]["timeout_sec"]);h.localization_ok=pose is not None;h.nav_ready=self.nav.ready;h.fault=self.fault;h.detail=d.reason;self.ph.publish(h)
        e=TargetEstimate();e.header.stamp=stamp;e.header.frame_id=self.cfg["frames"]["map"];e.target_id=self.cfg["target_id"]
        e.valid=selected is not None;e.global_visible=global_ok;e.local_visible=local_ok;e.selected_source=selected.source if selected else ""
        if xy:e.position_valid=True;e.position.x,e.position.y=xy
        if local_ok:e.local_valid=True;e.distance_m=l.distance;e.bearing_rad=l.bearing
        if selected:
            e.last_seen.sec=int(selected.stamp);e.last_seen.nanosec=int((selected.stamp%1)*1e9)
        hist=self.history.estimate(n)
        if hist and hist[4] and selected:e.velocity_valid=True;e.velocity.x,e.velocity.y=hist[2:4];e.moving=math.hypot(*hist[2:4])>0.03
        self.pe.publish(e)
        ss=SearchState();ss.header.stamp=stamp;ss.header.frame_id=self.cfg["frames"]["map"];ss.map_ready=self.grid is not None
        ss.active=self.search.started is not None and not self.search.exhausted(n) and d.state.startswith("SEARCH")
        ss.phase=d.state;ss.scan_index=self.search.index;ss.scan_total=len(self.search.goals);ss.detail=d.reason
        if ss.active and self.search.current:
            ss.waypoint_id=self.search.current.waypoint_id;ss.zone=self.search.current.zone
        if ss.active and self.search.prediction:
            ss.prediction_valid=True;ss.prediction.x,ss.prediction.y=self.search.prediction
        self.ps.publish(ss)
        self.metrics.emit("controller","tick",d.state,d.reason,duration_ms=(time.monotonic()-started)*1000.,pose=pose)

def main():
    rclpy.init();node=Controller()
    try:rclpy.spin(node)
    finally:node.nav.cancel();node.destroy_node();rclpy.shutdown()
