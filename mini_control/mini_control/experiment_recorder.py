"""Read-only ROS recorder: no camera image subscription and no movement publisher."""
import os
import socket
import subprocess
from pathlib import Path
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist,TwistStamped
from mini_interfaces.msg import TargetObservation,TargetEstimate,MissionState,ControlState,HealthState,SearchState,RuntimeMetric
from mini_common.config import node_config,now,seconds,load
from mini_common.ros_observation import from_msg
from mini_common.contracts import usable
from mini_common.ros_metrics import metric_qos
from mini_common.experiment import RunRecorder

def git_revision():
    try:return subprocess.check_output(["git","rev-parse","HEAD"],text=True,stderr=subprocess.DEVNULL,timeout=2).strip()
    except (subprocess.SubprocessError,OSError):return None

class ExperimentRecorder(Node):
    def __init__(self):
        super().__init__("mini_experiment_recorder")
        self.cfg=node_config(self);t=self.cfg["topics"]
        root=self.declare_parameter("output_dir","experiments/runs").value
        scenario=self.declare_parameter("scenario","unlabeled").value
        kind=self.declare_parameter("run_kind","unclassified").value
        search_path=self.declare_parameter("search_file","").value
        search=load(search_path) if search_path else None
        meta={"host":socket.gethostname(),"ros_domain_id":os.environ.get("ROS_DOMAIN_ID","0"),
              "rmw_implementation":os.environ.get("RMW_IMPLEMENTATION"),"git_revision":git_revision(),"ros_log_dir":os.environ.get("ROS_LOG_DIR"),
              "system_config":self.cfg,"search_config":search,
              "timestamp_note":"receive minus header is clock-dependent, not network RTT; verify synchronized hosts"}
        self.recorder=RunRecorder(root,scenario,kind,self.cfg["tracking"]["desired_distance_m"],meta)
        self.get_logger().info(f"RUN_RECORD={self.recorder.path.resolve()}")
        for source in ("global","local"):
            self.create_subscription(TargetObservation,t[source+"_observation"],lambda m,s=source:self.observation(m,s),10)
        self.create_subscription(MissionState,t["mission"],lambda m:self.basic("mission",m,("state","reason","tracking_enabled","target_id")),10)
        self.create_subscription(ControlState,t["mode"],lambda m:self.basic("mode",m,("mode","epoch","enabled","reason")),10)
        self.create_subscription(HealthState,t["health"],lambda m:self.basic("health",m,("global_fresh","local_fresh","localization_ok","nav_ready","fault","detail")),10)
        self.create_subscription(TargetEstimate,t["estimate"],self.estimate,10)
        self.create_subscription(SearchState,t["search_state"],self.search,10)
        self.create_subscription(RuntimeMetric,t["runtime_metric"],self.runtime,metric_qos())
        # Final output subscribed solely in explicit mode; no accidental motion or wrong type guesses.
        self.create_subscription(TwistStamped if t["nav_stamped"] else Twist,t["nav_cmd"],lambda m:self.command(m,"nav2"),10)
        self.create_subscription(TwistStamped,t["follow_cmd"],lambda m:self.command(m,"follow"),10)
        if kind=="fake":self.create_subscription(TwistStamped,t["fake_cmd"],lambda m:self.command(m,"fake_final"),10)
        elif kind=="real":self.create_subscription(TwistStamped if t["hardware_stamped"] else Twist,t["hardware_cmd"],lambda m:self.command(m,"hardware_final"),10)
        self.create_timer(5.,self.checkpoint)
    def checkpoint(self):
        try:self.recorder.checkpoint()
        except OSError as exc:self.get_logger().error(f"checkpoint failed: {exc}")
    def record(self,kind,m,fields):
        header=getattr(m,"header",None)
        try:
            self.recorder.record(kind,now(self),seconds(header.stamp) if header else None,fields,header.frame_id if header else "")
        except OSError as exc:
            self.get_logger().error(f"record failed: {exc}")
    def basic(self,kind,m,keys):
        self.record(kind,m,{k:getattr(m,k) for k in keys})
    def observation(self,m,source):
        row={k:getattr(m,k) for k in ("source","class_name","target_id","detected","confidence","position_valid","distance_valid")}
        row.update(x=m.position.x if m.position_valid else None,y=m.position.y if m.position_valid else None,
                   distance_m=m.distance_m if m.distance_valid else None,bearing_rad=m.bearing_rad if m.distance_valid else None,
                   depth_stamp=seconds(m.depth_stamp) or None,usable=usable(from_msg(m,source,now(self)),now(self),self.cfg))
        self.record("observation",m,row)
    def estimate(self,m):
        row={k:getattr(m,k) for k in ("valid","global_visible","local_visible","selected_source","position_valid","local_valid","velocity_valid","moving")}
        row.update(x=m.position.x if m.position_valid else None,y=m.position.y if m.position_valid else None,
                   distance_m=m.distance_m if m.local_valid else None,bearing_rad=m.bearing_rad if m.local_valid else None,
                   vx=m.velocity.x if m.velocity_valid else None,vy=m.velocity.y if m.velocity_valid else None,last_seen=seconds(m.last_seen) or None)
        self.record("estimate",m,row)
    def search(self,m):
        row={k:getattr(m,k) for k in ("phase","map_ready","active","waypoint_id","zone","scan_index","scan_total","prediction_valid","detail")}
        row.update(prediction_x=m.prediction.x if m.prediction_valid else None,prediction_y=m.prediction.y if m.prediction_valid else None)
        self.record("search",m,row)
    def command(self,m,stream):
        t=m.twist if isinstance(m,TwistStamped) else m
        self.record("command",m,{"stream":stream,"linear_x":t.linear.x,"angular_z":t.angular.z})
    def runtime(self,m):
        row={k:getattr(m,k) for k in ("source","event","status","detail","duration_ms","capture_age_ms","rgb_depth_skew_ms",
                                    "payload_bytes","width","height","encoding","pose_valid")}
        row.update(capture_stamp=seconds(m.capture_stamp) or None,x=m.x if m.pose_valid else None,y=m.y if m.pose_valid else None,yaw=m.yaw if m.pose_valid else None)
        self.record("runtime",m,row)
def main():
    rclpy.init();node=ExperimentRecorder()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        try:node.recorder.close()
        finally:
            node.destroy_node()
            if rclpy.ok():rclpy.shutdown()
