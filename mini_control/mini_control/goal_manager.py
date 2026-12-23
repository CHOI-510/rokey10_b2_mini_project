import math

class GoalManager:
    def __init__(self, cfg):
        self.interval=cfg["tracking"]["goal_update_interval_sec"]
        self.delta=cfg["tracking"]["goal_update_distance_m"]
        self.last=None
        self.sent_at=-float("inf")
    def reset(self):
        self.last=None
        self.sent_at=-float("inf")
    def should_send(self,goal,now,active):
        if now-self.sent_at<self.interval: return False
        if not active or self.last is None: return True
        return math.hypot(goal[0]-self.last[0],goal[1]-self.last[1])>=self.delta
    def mark(self,goal,now):
        self.last=goal
        self.sent_at=now
