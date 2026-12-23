import math

def approach_goal(robot, target, desired, deadband=0.0):
    dx,dy=target[0]-robot[0],target[1]-robot[1]
    d=math.hypot(dx,dy)
    if d <= desired+deadband or d <= 1e-9:
        return None
    return (target[0]-desired*dx/d,target[1]-desired*dy/d,math.atan2(dy,dx))

def quaternion_yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))

def to_map(robot, distance, bearing):
    x,y,yaw=robot
    a=yaw+bearing
    return x+distance*math.cos(a),y+distance*math.sin(a)
