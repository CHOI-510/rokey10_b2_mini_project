"""Invoke actual adapter methods with minimal ROS/camera doubles; not a ROS integration test."""
import importlib.util
from pathlib import Path
from types import ModuleType, SimpleNamespace as NS
from unittest import TestCase, mock

from mini_vision.latest_frame import LatestFrameBuffer

ROOT=Path(__file__).resolve().parents[1]


def module(name, **fields):
    m=ModuleType(name)
    m.__dict__.update(fields)
    return m


def stamp(t):
    return NS(sec=int(t),nanosec=round((t-int(t))*1e9))


def msg():
    return NS(header=NS(stamp=None,frame_id=""),position=NS(x=0.,y=0.),
              detected=False,confidence=0.,position_valid=False,distance_valid=False)


def load_adapter(name):
    # Import the real Python file without ROS runtime or camera/GPU access.
    modules={
        "cv2":module("cv2"),
        "rclpy":module("rclpy"),
        "rclpy.node":module("rclpy.node",Node=object),
        "rclpy.qos":module("rclpy.qos",qos_profile_sensor_data=None,QoSProfile=object,HistoryPolicy=object,ReliabilityPolicy=object,DurabilityPolicy=object),
        "sensor_msgs":module("sensor_msgs"),
        "sensor_msgs.msg":module("sensor_msgs.msg",Image=object,CameraInfo=object),
        "mini_interfaces":module("mini_interfaces"),
        "mini_interfaces.msg":module("mini_interfaces.msg",TargetObservation=msg),
        "mini_common.ros_metrics":module("mini_common.ros_metrics",MetricPublisher=object),
    }
    spec=importlib.util.spec_from_file_location("_off_"+name,ROOT/"mini_vision"/"mini_vision"/(name+".py"))
    m=importlib.util.module_from_spec(spec)
    with mock.patch.dict("sys.modules",modules):spec.loader.exec_module(m)
    return m


class VisionAdapterTests(TestCase):
    @classmethod
    def setUpClass(cls):
        cls.global_module=load_adapter("global_detector")
        cls.local_module=load_adapter("local_detector")

    def node(self,kind):
        node_type=self.global_module.GlobalDetector if kind=="global" else self.local_module.LocalDetector
        n=object.__new__(node_type)
        n.cfg={"tracking":{"global":{"timeout_sec":1.5},"local":{"timeout_sec":1.0,"depth_timeout_sec":.8,"max_rgb_depth_skew_sec":.3}},
               "frames":{"map":"map","base":"base_link"},"target_id":"rc_car_1","vision":{"imgsz":640,"confidence":.5}}
        n.t=100.5
        n.get_clock=lambda:NS(now=lambda:NS(nanoseconds=int(n.t*1e9)))
        n.metrics=NS(emit=mock.Mock())
        n.pub=NS(publish=mock.Mock())
        n.frames=LatestFrameBuffer()
        n.cal={"image_width":640,"image_height":480}
        n.model=NS(predict=mock.Mock(return_value=[NS(boxes=[])]))
        n.depth=None;n.info=None
        return n

    def test_global_latest_stamp_and_negative(self):
        n=self.node("global")
        n.frames.offer(NS(shape=(480,640,3)),stamp(99.8))
        latest=stamp(100.2)
        n.frames.offer(NS(shape=(480,640,3)),latest)
        n.tick()
        n.model.predict.assert_called_once()
        out=n.pub.publish.call_args.args[0]
        self.assertIs(out.header.stamp,latest)
        self.assertFalse(out.detected)

    def test_global_stale_result_not_published(self):
        n=self.node("global")
        n.frames.offer(NS(shape=(480,640,3)),stamp(100.))
        def slow(*args,**kwargs):
            n.t=102.
            return [NS(boxes=[])]
        n.model.predict.side_effect=slow
        n.tick()
        n.pub.publish.assert_not_called()
        self.assertIn(("global_rgb","frame_drop","stale_after"),[x.args[:3] for x in n.metrics.emit.call_args_list])

    def test_local_callback_only_queues_and_keeps_snapshot(self):
        n=self.node("local")
        n.infer_and_project=mock.Mock(return_value={"detected":False})
        rgb=NS(header=NS(stamp=stamp(100.)),data=b"x",width=1,height=1,encoding="rgb8")
        depth=NS(header=NS(stamp=stamp(100.)))
        n.depth=depth
        n.on_rgb(rgb)
        n.infer_and_project.assert_not_called()
        n.depth=NS(header=NS(stamp=stamp(100.3)))
        n.process_frame(n.frames.take())
        n.infer_and_project.assert_called_once_with(rgb,depth,None)
        self.assertIs(n.pub.publish.call_args.args[0].header.stamp,rgb.header.stamp)

    def test_local_template_and_stale_inference_do_not_publish(self):
        n=self.node("local")
        rgb=NS(header=NS(stamp=stamp(100.)))
        n.frames.offer((rgb,None,None),rgb.header.stamp)
        n.process_frame(n.frames.take())
        n.pub.publish.assert_not_called()
        self.assertIn(("local_rgb","frame_process","unavailable"),[x.args[:3] for x in n.metrics.emit.call_args_list])
        def slow(*args):
            n.t=102.
            return {"detected":False}
        n.infer_and_project=slow
        n.frames.offer((rgb,None,None),rgb.header.stamp)
        n.process_frame(n.frames.take())
        n.pub.publish.assert_not_called()
        self.assertIn(("local_rgb","frame_drop","stale_after"),[x.args[:3] for x in n.metrics.emit.call_args_list])
