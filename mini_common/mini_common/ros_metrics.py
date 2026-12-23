"""Best-effort, small telemetry only. Never use it to drive the robot."""
import math
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from mini_interfaces.msg import RuntimeMetric
from mini_common.config import seconds

def metric_qos():
    return QoSProfile(depth=30,reliability=ReliabilityPolicy.BEST_EFFORT,durability=DurabilityPolicy.VOLATILE)

class MetricPublisher:
    def __init__(self,node,cfg):
        self.node=node
        self.pub=node.create_publisher(RuntimeMetric,cfg["topics"]["runtime_metric"],metric_qos())
    def emit(self,source,event,status="",detail="",capture=None,duration_ms=None,payload_bytes=0,width=0,height=0,encoding="",skew_ms=None,pose=None):
        # Logging must be isolated from decisions even if shutdown/publisher has an error.
        try:
            m=RuntimeMetric();m.header.stamp=self.node.get_clock().now().to_msg()
            m.source=source;m.event=event;m.status=status;m.detail=str(detail)
            m.duration_ms=math.nan if duration_ms is None else float(duration_ms)
            m.capture_age_ms=math.nan;m.rgb_depth_skew_ms=math.nan if skew_ms is None else float(skew_ms)
            if capture is not None and seconds(capture)>0:
                m.capture_stamp=capture;m.capture_age_ms=(seconds(m.header.stamp)-seconds(capture))*1000.
            m.payload_bytes=int(payload_bytes);m.width=int(width);m.height=int(height);m.encoding=encoding
            if pose is not None:
                m.pose_valid=True;m.x,m.y,m.yaw=map(float,pose)
            self.pub.publish(m)
        except Exception:
            # A failed observer never changes a running mission or motion gate.
            pass
