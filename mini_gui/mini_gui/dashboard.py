"""Lightweight operator UI (optional; ROS spin integrated with Tk event loop)."""
import tkinter as tk
import rclpy
from rclpy.node import Node
from mini_interfaces.msg import MissionState,ControlState,TargetEstimate,HealthState,SearchState
from std_srvs.srv import Trigger
from mini_common.config import node_config

class Dashboard(Node):
    def __init__(self,root):
        super().__init__("mini_dashboard");self.cfg=node_config(self);t=self.cfg["topics"];self.root=root
        root.title("MINI PROJECT | RC car tracking")
        self.labels={}
        for name in ("mission","mode","target","health","search","service"):
            v=tk.StringVar(value=name+": waiting");self.labels[name]=v;tk.Label(root,textvariable=v,anchor="w",font=("TkDefaultFont",12)).pack(fill="x",padx=12,pady=5)
        self.create_subscription(MissionState,t["mission"],lambda m:self.set("mission",f"{m.state} | {m.reason}"),10)
        self.create_subscription(ControlState,t["mode"],lambda m:self.set("mode",("HOLD","NAV2","FOLLOW")[m.mode] if m.mode in (0,1,2) else "UNKNOWN"),10)
        self.create_subscription(TargetEstimate,t["estimate"],lambda m:self.set("target",f"global={m.global_visible} local={m.local_visible} | {m.selected_source or '-'} | d={m.distance_m:.2f}m" if m.local_valid else f"global={m.global_visible} local={m.local_visible} | {m.selected_source or '-'}"),10)
        self.create_subscription(HealthState,t["health"],lambda m:self.set("health",f"global fresh={m.global_fresh} local fresh={m.local_fresh} TF={m.localization_ok} Nav2={m.nav_ready} fault={m.fault}"),10)
        self.create_subscription(SearchState,t["search_state"],lambda m:self.set("search",f"{m.phase} | {m.waypoint_id or '-'} {m.scan_index}/{m.scan_total} | map={m.map_ready}"),10)
        self.clients={n:self.create_client(Trigger,t[n]) for n in ("start","stop")}
        for n in self.clients:tk.Button(root,text=n.upper(),command=lambda n=n:self.request(n),width=18).pack(side="left",padx=12,pady=12)
        root.after(50,self.tick)
    def set(self,name,value):self.labels[name].set(name+": "+value)
    def request(self,n):
        c=self.clients[n]
        if not c.service_is_ready():self.set("service","not available");return
        c.call_async(Trigger.Request()).add_done_callback(lambda f:self.set("service",f.result().message))
    def tick(self):
        if rclpy.ok():rclpy.spin_once(self,timeout_sec=0.);self.root.after(50,self.tick)
def main():
    rclpy.init();root=tk.Tk();node=Dashboard(root)
    try:root.mainloop()
    finally:node.destroy_node();rclpy.shutdown()
