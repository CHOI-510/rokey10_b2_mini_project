"""RViz MarkerArray: calibrated webcam FOV, validated search points and current target."""
from pathlib import Path
import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker,MarkerArray
from geometry_msgs.msg import Point
from mini_interfaces.msg import TargetEstimate,SearchState
from mini_common.config import node_config,load,now,seconds

class Overlay(Node):
    def __init__(self):
        super().__init__("mini_map_overlay")
        self.cfg=node_config(self)
        self.search=load(self.declare_parameter("search_file",str(Path(self.get_parameter("config_file").value).with_name("search.yaml"))).value)
        self.target=None;self.status=None
        self.create_subscription(SearchState,self.cfg["topics"]["search_state"],self.update_search,10)
        self.create_subscription(TargetEstimate,self.cfg["topics"]["estimate"],self.update,10)
        self.pub=self.create_publisher(MarkerArray,"/mini/gui/map_overlay",10)
        self.create_timer(.25,self.tick)
    def update(self,msg):self.target=msg
    def update_search(self,msg):self.status=msg
    def marker(self,i,kind,color):
        m=Marker();m.header.stamp=self.get_clock().now().to_msg();m.header.frame_id=self.cfg["frames"]["map"]
        m.ns="mini_project";m.id=i;m.type=kind;m.action=Marker.ADD;m.pose.orientation.w=1.
        m.color.r,m.color.g,m.color.b,m.color.a=color
        m.scale.x=m.scale.y=m.scale.z=.08
        return m
    def tick(self):
        out=MarkerArray()
        polygon=self.search["webcam_coverage"]
        if len(polygon)>=3:
            m=self.marker(1,Marker.LINE_STRIP,(.0,.8,.6,.8));m.scale.x=.025
            for x,y in polygon+[polygon[0]]:m.points.append(Point(x=float(x),y=float(y),z=.02))
            out.markers.append(m)
        for j,polygon in enumerate(self.search.get("webcam_occlusions",[])):
            if len(polygon)>=3:
                m=self.marker(500+j,Marker.LINE_STRIP,(.8,.15,.1,.8));m.scale.x=.025
                for x,y in polygon+[polygon[0]]:m.points.append(Point(x=float(x),y=float(y),z=.02))
                out.markers.append(m)
        for i,p in enumerate(self.search["waypoints"]):
            active=self.status and self.status.active and self.status.waypoint_id==p["id"] and 0<=now(self)-seconds(self.status.header.stamp)<1.0
            m=self.marker(100+i,Marker.SPHERE,(.1,.8,1.,1.) if active else (.9,.6,.1,.9));m.pose.position.x=float(p["x"]);m.pose.position.y=float(p["y"]);m.pose.position.z=.05
            out.markers.append(m)
        m=self.marker(2,Marker.SPHERE,(1.,.1,.1,1.))
        if self.target and self.target.position_valid and 0<=now(self)-seconds(self.target.header.stamp)<1.0:
            m.pose.position=self.target.position;m.pose.position.z=.08
        else:m.action=Marker.DELETE
        out.markers.append(m)
        m=self.marker(3,Marker.SPHERE,(.8,.3,1.,.8))
        if self.status and self.status.prediction_valid and 0<=now(self)-seconds(self.status.header.stamp)<1.0:
            m.pose.position=self.status.prediction;m.pose.position.z=.08
        else:m.action=Marker.DELETE
        out.markers.append(m);self.pub.publish(out)
def main():
    rclpy.init();n=Overlay()
    try:rclpy.spin(n)
    finally:n.destroy_node();rclpy.shutdown()
