"""Working fixed-webcam adapter once actual model/calibration are supplied."""
import time
import cv2
import rclpy
from rclpy.node import Node
from mini_interfaces.msg import TargetObservation
from mini_common.config import node_config,load
from mini_common.ros_metrics import MetricPublisher
from mini_vision.homography import project,inside_roi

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
        self.create_timer(0.1,self.tick)
    def tick(self):
        start=time.monotonic();ok,frame=self.cap.read();stamp=self.get_clock().now().to_msg()
        if not ok:
            self.metrics.emit("global_rgb","frame_read","error",duration_ms=(time.monotonic()-start)*1000.)
            return  # silence -> stale, distinct from negative
        self.metrics.emit("global_rgb","frame_receive","ok","USB host receipt stamp, not hardware exposure",
                          capture=stamp,duration_ms=(time.monotonic()-start)*1000.,payload_bytes=frame.nbytes,
                          width=frame.shape[1],height=frame.shape[0],encoding="bgr8")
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
        self.pub.publish(msg)
        self.metrics.emit("global_rgb","frame_process","positive_valid" if msg.position_valid else ("positive_invalid" if msg.detected else "negative"),
                          capture=stamp,duration_ms=(time.monotonic()-started)*1000.)

def main():
    rclpy.init();node=GlobalDetector()
    try:rclpy.spin(node)
    finally:node.cap.release();node.destroy_node();rclpy.shutdown()
