"""Working fixed-webcam adapter once actual model/calibration are supplied."""
import time
import threading
import json
import cv2
import rclpy
from rclpy.node import Node
from mini_interfaces.msg import TargetObservation
from mini_common.config import node_config,load,seconds,now
from mini_common.ros_metrics import MetricPublisher
from mini_vision.homography import project,inside_roi
from mini_vision.latest_frame import LatestFrameBuffer,valid_stamp

class GlobalDetector(Node):
    def __init__(self):
        super().__init__("mini_global_detector");self.cfg=node_config(self);v=self.cfg["vision"]
        from ultralytics import YOLO
        self.model=YOLO(self.declare_parameter("model_path",v["global_model"]).value)
        self.cal=load(self.declare_parameter("calibration_file",v["calibration_file"]).value)
        if not self.cal.get("validated",False):raise RuntimeError("Calibrate actual webcam first; validated=false")
        if self.cal["frame_id"]!=self.cfg["frames"]["map"]:raise RuntimeError("Map frame mismatch")
        self.cap=cv2.VideoCapture(self.declare_parameter("camera_device",v["webcam_device"]).value)
        if not self.cap.isOpened():raise RuntimeError("Webcam not available")
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH,self.cal["image_width"]);self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT,self.cal["image_height"])
        self.pub=self.create_publisher(TargetObservation,self.cfg["topics"]["global_observation"],10)
        self.metrics=MetricPublisher(self,self.cfg)
        self.frames=LatestFrameBuffer();self.capture_stop=threading.Event()
        self.capture_thread=threading.Thread(target=self.capture_loop,name="webcam-capture",daemon=True)
        self.capture_thread.start()
        self.create_timer(0.1,self.tick)

    def capture_loop(self):
        # Only this thread reads/releases the camera. Inference remains one timer callback.
        try:
            while not self.capture_stop.is_set():
                started=time.monotonic()
                ok,frame=self.cap.read()
                if self.capture_stop.is_set():break
                stamp=self.get_clock().now().to_msg()
                if not ok:
                    self.metrics.emit("global_rgb","frame_read","error",duration_ms=(time.monotonic()-started)*1000.)
                    self.capture_stop.wait(0.1)
                    continue
                self.metrics.emit("global_rgb","frame_receive","ok","USB host receipt stamp, not hardware exposure",
                                  capture=stamp,duration_ms=(time.monotonic()-started)*1000.,payload_bytes=frame.nbytes,
                                  width=frame.shape[1],height=frame.shape[0],encoding="bgr8")
                accepted,replaced=self.frames.offer(frame,stamp)
                if accepted and replaced is not None:
                    self.metrics.emit("global_rgb","frame_drop","overwritten",json.dumps(self.frames.counts()),capture=replaced.stamp)
        except Exception as exc:
            if not self.capture_stop.is_set():
                self.metrics.emit("global_rgb","frame_read","error",str(exc))
                self.get_logger().error(f"Webcam capture stopped: {exc}")
        finally:
            self.frames.close()
            self.cap.release()

    def close(self):
        self.capture_stop.set();self.frames.close()
        self.capture_thread.join(timeout=2.)
        if self.capture_thread.is_alive():
            self.get_logger().warning("Webcam read blocked at shutdown; capture thread will release when read returns")

    def frame_fresh(self,stamp):
        return valid_stamp(seconds(stamp),now(self),self.cfg["tracking"]["global"]["timeout_sec"])

    def tick(self):
        job=self.frames.take()
        if job is None:return
        stamp,frame=job.stamp,job.payload
        self.metrics.emit("global_rgb","frame_queue_wait","ok",capture=stamp,duration_ms=(time.monotonic()-job.queued_at)*1000.)
        if not self.frame_fresh(stamp):
            self.metrics.emit("global_rgb","frame_drop","stale_before",capture=stamp)
            return
        if (frame.shape[1],frame.shape[0])!=(self.cal["image_width"],self.cal["image_height"]):
            self.metrics.emit("global_rgb","frame_process","invalid","calibration resolution mismatch",capture=stamp)
            self.get_logger().error("Calibration resolution mismatch");return
        started=time.monotonic()
        msg=TargetObservation();msg.header.stamp=stamp;msg.header.frame_id=self.cfg["frames"]["map"]
        msg.source="global";msg.target_id=self.cfg["target_id"];msg.class_name="rc_car"
        inference_started=time.monotonic()
        result=self.model.predict(frame,imgsz=self.cfg["vision"]["imgsz"],conf=self.cfg["vision"]["confidence"],verbose=False)[0]
        self.metrics.emit("global_rgb","model_inference","ok",capture=stamp,duration_ms=(time.monotonic()-inference_started)*1000.)
        candidates=[]
        for box in result.boxes:
            name=str(result.names[int(box.cls.item())]).lower().replace(" ","_")
            if name!="rc_car":continue
            x1,y1,x2,y2=box.xyxy[0].tolist();u,v=(x1+x2)/2,y2
            candidates.append((float(box.conf.item()),u,v))
        if candidates:
            conf,u,v=max(candidates)
            msg.detected=True;msg.confidence=conf
            if inside_roi(u,v,self.cal["pixel_roi"]):
                xy=project(u,v,self.cal["homography"])
                if xy:msg.position_valid=True;msg.position.x,msg.position.y=xy
        if self.frames.closed:return
        if not self.frame_fresh(stamp):
            self.metrics.emit("global_rgb","frame_drop","stale_after",capture=stamp,duration_ms=(time.monotonic()-started)*1000.)
            return
        self.pub.publish(msg)
        self.metrics.emit("global_rgb","frame_process","positive_valid" if msg.position_valid else ("positive_invalid" if msg.detected else "negative"),
                          capture=stamp,duration_ms=(time.monotonic()-started)*1000.)

def main():
    rclpy.init();node=GlobalDetector()
    try:rclpy.spin(node)
    finally:
        node.close();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
