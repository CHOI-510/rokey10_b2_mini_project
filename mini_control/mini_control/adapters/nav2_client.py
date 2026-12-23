"""Asynchronous single-goal adapter. Never grant FOLLOW while a NAV goal is unresolved."""
import math,time
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus

class Nav2Client:
    def __init__(self,node,cfg,metrics=None):
        self.node=node;self.cfg=cfg;self.metrics=metrics;self.tag="";self.requested_at=None;self.goal_seq=0
        self.client=ActionClient(node,NavigateToPose,cfg["topics"]["nav_action"])
        self.pending=False;self.handle=None;self.cancel_requested=False;self.cancel_sent=False
        self.completed=None;self.error=None
    def log(self,event,status="",detail="",pose=None,context=None):
        if self.metrics:
            seq,tag,at=context if context is not None else (self.goal_seq,self.tag,self.requested_at)
            age=None if at is None else (time.monotonic()-at)*1000.
            self.metrics.emit("nav2",event,status,f"goal_id={seq} tag={tag} {detail}".strip(),duration_ms=age,pose=pose)
    @property
    def ready(self):return self.client.server_is_ready()
    @property
    def active(self):return self.pending or self.handle is not None
    def send(self,goal,tag):
        if self.active or not self.ready or self.error:return False
        msg=NavigateToPose.Goal()
        msg.pose.header.frame_id=self.cfg["frames"]["map"]
        msg.pose.header.stamp=self.node.get_clock().now().to_msg()
        msg.pose.pose.position.x,msg.pose.pose.position.y=goal[:2]
        msg.pose.pose.orientation.z=math.sin(goal[2]/2);msg.pose.pose.orientation.w=math.cos(goal[2]/2)
        self.pending=True;self.cancel_requested=False;self.cancel_sent=False;self.tag=tag;self.requested_at=time.monotonic();self.goal_seq+=1
        self.log("goal_request",pose=goal)
        try:self.client.send_goal_async(msg).add_done_callback(lambda f:self._accepted(f,tag))
        except Exception as e:self.pending=False;self.error=str(e);self.log("goal_error","send_failed",e);return False
        return True
    def _accepted(self,future,tag):
        self.pending=False
        try:
            h=future.result()
            if not h.accepted:
                self.log("goal_terminal","rejected")
                if not self.cancel_requested:self.completed=(tag,False)
                self.cancel_requested=False;self.cancel_sent=False;return
            self.handle=h;self.log("goal_accepted")
            h.get_result_async().add_done_callback(lambda f:self._result(f,tag))
            if self.cancel_requested:self.cancel()
        except Exception as e:self.error=str(e)
    def _result(self,future,tag):
        try:
            status=future.result().status
            label={GoalStatus.STATUS_SUCCEEDED:"succeeded",GoalStatus.STATUS_CANCELED:"canceled",GoalStatus.STATUS_ABORTED:"aborted"}.get(status,str(status))
            self.log("goal_terminal",label)
            if not self.cancel_requested:self.completed=(tag,status==GoalStatus.STATUS_SUCCEEDED)
        except Exception as e:self.error=str(e)
        finally:self.handle=None;self.cancel_sent=False;self.cancel_requested=False
    def cancel(self):
        if not self.active:return
        if not self.cancel_requested:self.log("goal_cancel_requested")
        self.cancel_requested=True
        if self.handle is not None and not self.cancel_sent:
            self.cancel_sent=True
            try:
                context=(self.goal_seq,self.tag,self.requested_at)
                self.handle.cancel_goal_async().add_done_callback(lambda f:self._canceled(f,context))
            except Exception as e:self.error=str(e)
    def _canceled(self,f,context):
        try:
            r=f.result()
            self.log("goal_cancel_reply","ack" if r.goals_canceling else "not_ack",context=context)
            # Terminal result may race cancel response; keep HOLD until result is known.
            if not r.goals_canceling and self.active:self.node.get_logger().warning("Cancel not acknowledged; HOLD until terminal result")
        except Exception as e:self.error=str(e)
