"""TEAM TEMPLATE: connect OAK-D RGB/depth; do not treat resized depth as registered RGB."""
import time
import threading
import json
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, HistoryPolicy, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import Image,CameraInfo
from mini_interfaces.msg import TargetObservation
from mini_common.config import node_config,seconds,now
from mini_common.ros_metrics import MetricPublisher
from mini_vision.latest_frame import LatestFrameBuffer,valid_stamp

class LocalDetector(Node):
    def __init__(self):
        super().__init__("mini_local_detector")
        self.cfg=node_config(self);v=self.cfg["vision"]
        self.model_path=self.declare_parameter("model_path",v["local_model"]).value
        self.depth=None;self.info=None
        self.pub=self.create_publisher(TargetObservation,self.cfg["topics"]["local_observation"],10)
        self.metrics=MetricPublisher(self,self.cfg)
        self.frames=LatestFrameBuffer()
        rgb_qos=QoSProfile(history=HistoryPolicy.KEEP_LAST,depth=1,
                           reliability=ReliabilityPolicy.BEST_EFFORT,durability=DurabilityPolicy.VOLATILE)
        self.create_subscription(Image,v["rgb_topic"],self.on_rgb,rgb_qos)
        self.create_subscription(Image,v["depth_topic"],self.on_depth,qos_profile_sensor_data)
        self.create_subscription(CameraInfo,v["camera_info_topic"],self.on_info,qos_profile_sensor_data)
        self.worker=threading.Thread(target=self.process_loop,name="local-inference",daemon=True)
        self.worker.start()
        self.get_logger().warning("LOCAL TEMPLATE: metric output disabled until registration/TF implemented")
    def frame_received(self,source,m):
        self.metrics.emit(source,"frame_receive","ok",capture=m.header.stamp,payload_bytes=len(m.data),
                          width=m.width,height=m.height,encoding=m.encoding)
    def on_depth(self,m):
        self.depth=m;self.frame_received("local_depth",m)
    def on_info(self,m):self.info=m
    def infer_and_project(self,rgb,depth,info):
        # Log actual model.predict elapsed using self.metrics.emit("local_rgb", "model_inference", "ok",
        # capture=rgb.header.stamp, duration_ms=elapsed_ms) separately from frame_process.
        # TODO(local team): YOLO rc_car, matched RGB/depth acquisition stamps,
        # verify registered depth + units + intrinsics, robust depth ROI,
        # TF camera optical -> configured base frame AT acquisition stamp.
        # Return None for unimplemented/invalid data, or dict:
        # {"detected":True,"confidence":0.93,"x":0.8,"y":0.1,"depth_stamp":depth.header.stamp}
        # x/y are METERS in base frame; x forward, y left.
        # Return {"detected":False} only for an actually processed negative frame.
        return None
    def on_rgb(self,rgb):
        # Take the latest depth/info snapshot at RGB receipt, like the original callback.
        self.frame_received("local_rgb",rgb)
        accepted,replaced=self.frames.offer((rgb,self.depth,self.info),rgb.header.stamp)
        if accepted and replaced is not None:
            self.metrics.emit("local_rgb","frame_drop","overwritten",json.dumps(self.frames.counts()),capture=replaced.stamp)

    def close(self):
        self.frames.close()
        self.worker.join(timeout=2.)
        if self.worker.is_alive():
            self.get_logger().warning("Inference still running at shutdown; result will be discarded")

    def frame_fresh(self,stamp):
        return valid_stamp(seconds(stamp),now(self),self.cfg["tracking"]["local"]["timeout_sec"])

    def process_loop(self):
        while True:
            job=self.frames.take(timeout=None)
            if job is None:return
            try:self.process_frame(job)
            except Exception as exc:
                if not self.frames.closed:
                    self.metrics.emit("local_rgb","frame_process","error",str(exc),capture=job.stamp)
                    self.get_logger().error(f"Local inference failed: {exc}")

    def process_frame(self,job):
        rgb,depth,info=job.payload
        stamp=job.stamp
        self.metrics.emit("local_rgb","frame_queue_wait","ok",capture=stamp,duration_ms=(time.monotonic()-job.queued_at)*1000.)
        if not self.frame_fresh(stamp):
            self.metrics.emit("local_rgb","frame_drop","stale_before",capture=stamp)
            return
        if depth is not None:
            # Diagnostic only; the hook and existing downstream metric validity contract remain authoritative.
            skew=(seconds(stamp)-seconds(depth.header.stamp))*1000.
            t=self.cfg["tracking"]["local"]
            valid=(valid_stamp(seconds(depth.header.stamp),now(self),t["depth_timeout_sec"])
                   and abs(skew)<=t["max_rgb_depth_skew_sec"]*1000.)
            self.metrics.emit("local_rgb","rgb_depth_pair","within_bounds" if valid else "outside_bounds",
                              capture=stamp,skew_ms=skew)
        else:
            self.metrics.emit("local_rgb","rgb_depth_pair","missing_depth",capture=stamp)
        started=time.monotonic()
        out=self.infer_and_project(rgb,depth,info)
        if self.frames.closed:return
        if not self.frame_fresh(stamp):
            self.metrics.emit("local_rgb","frame_drop","stale_after",capture=stamp,duration_ms=(time.monotonic()-started)*1000.)
            return
        if out is None:
            self.metrics.emit("local_rgb","frame_process","unavailable","local metric hook unavailable",capture=rgb.header.stamp,duration_ms=(time.monotonic()-started)*1000.)
            return  # unavailable, not a negative detection
        import math
        msg=TargetObservation();msg.header.stamp=rgb.header.stamp;msg.header.frame_id=self.cfg["frames"]["base"]
        msg.source="local";msg.class_name="rc_car";msg.target_id=self.cfg["target_id"]
        msg.detected=bool(out["detected"]);msg.confidence=float(out.get("confidence",0.))
        if msg.detected and all(k in out for k in ("x","y","depth_stamp")):
            x,y=float(out["x"]),float(out["y"])
            if math.isfinite(x) and math.isfinite(y) and x>0:
                msg.position_valid=True;msg.position.x=x;msg.position.y=y
                msg.distance_valid=True;msg.distance_m=math.hypot(x,y);msg.bearing_rad=math.atan2(y,x)
                msg.depth_stamp=out["depth_stamp"]
        self.pub.publish(msg)
        skew=(seconds(msg.header.stamp)-seconds(msg.depth_stamp))*1000. if msg.distance_valid else None
        self.metrics.emit("local_rgb","frame_process","positive_valid" if msg.distance_valid else ("positive_invalid" if msg.detected else "negative"),
                          capture=rgb.header.stamp,duration_ms=(time.monotonic()-started)*1000.,skew_ms=skew)
def main():
    rclpy.init();node=LocalDetector()
    try:rclpy.spin(node)
    finally:
        node.close();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
