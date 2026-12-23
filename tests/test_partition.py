import math
import unittest
from pathlib import Path
from mini_common.config import load
from mini_common.contracts import Observation
from mini_common.geometry import to_map
from mini_common.static_grid import StaticGrid,map_approach
from mini_control.mission_fsm import MissionFSM,HOLD,NAV2,FOLLOW,observation_status
from mini_control.search_manager import SearchManager,make_plan,coverage_rank
from mini_fake.partition_fixture import fixture,local_visible,target_position,global_visible

ROOT=Path(__file__).resolve().parents[1]
def obs(src,t,detected=False,**kw):
    d=dict(source=src,stamp=t,received=t,detected=detected,confidence=.95 if detected else 0.,frame="map" if src=="global" else "base_link")
    if detected and src=="global":d["position"]=(2.25,.65)
    if detected and src=="local":d.update(distance=1.,bearing=0.,depth_stamp=t)
    d.update(kw);return Observation(**d)

class PartitionTests(unittest.TestCase):
    def setUp(self):
        self.cfg=load(ROOT/"mini_bringup/config/system.yaml")
        self.search=load(ROOT/"mini_bringup/config/fake_partition_search.yaml")
        self.grid,self.robot,self.target=fixture(True)
        self.fsm=MissionFSM(self.cfg,self.search);self.fsm.enabled=True
    def step(self,t,g=None,l=None,robot=None,nav=True,grid=True,local_xy=None,prediction=None):
        return self.fsm.step(t,g,l,robot or self.robot,nav,False,self.grid if grid else None,prediction,local_xy)
    def test_corner_touch_blocks_ray(self):
        g=StaticGrid(3,3,1,(0,0,0),[0,100,0,0,0,0,0,0,0],0)
        self.assertFalse(g.line_free((.5,.5),(1.5,1.5)))
    def test_wall_blocks_direct_vision(self):
        self.assertFalse(self.grid.line_free(self.robot,self.target))
        self.assertFalse(local_visible(self.grid,self.robot,self.target,max_range=5))
    def test_route_around_partition(self):
        path=self.grid.route(self.robot,self.target)
        self.assertTrue(path)
        self.assertTrue(any(y>1.65 for x,y in path))
        a=self.robot
        for b in path:
            self.assertTrue(self.grid.line_free(a,b,True))
            a=b
    def test_approach_across_partition(self):
        k,g=map_approach(self.grid,self.robot,self.target,.6,.1)
        self.assertEqual(k,"goal");self.assertTrue(self.grid.safe(g))
        self.assertTrue(self.grid.line_free(g,self.target))
        self.assertTrue(math.isfinite(self.grid.path_distance(self.robot,g)))
    def test_no_false_hold_across_wall(self):
        pose=(1.18,.75,0.);target=(1.78,.75)
        self.assertLessEqual(math.dist(pose[:2],target),.7)
        self.assertFalse(self.grid.line_free(pose,target))
        kind,goal=map_approach(self.grid,pose,target,.6,.1)
        self.assertNotEqual(kind,"hold")
        if goal:self.assertTrue(self.grid.line_free(goal,target))
    def test_real_empty_no_motion(self):
        self.fsm=MissionFSM(self.cfg,load(ROOT/"mini_bringup/config/search.yaml"));self.fsm.enabled=True
        self.assertEqual(self.step(10,obs("global",10),obs("local",10)).state,"SEARCH_EXHAUSTED")
    def test_search_requires_map(self):
        self.assertEqual(self.step(10,obs("global",10),obs("local",10),grid=False).state,"WAIT_MAP")
    def test_global_requires_map(self):
        self.step(10,obs("global",10,True),obs("local",10),grid=False)
        self.assertEqual(self.step(10.2,obs("global",10.2,True),obs("local",10.2),grid=False).state,"WAIT_MAP")
    def test_both_stale_hold(self):
        self.assertEqual(self.step(10).state,"WAIT_SENSOR");self.assertEqual(self.step(10).mode,HOLD)
    def test_local_stale_global_negative_no_scan(self):
        self.assertEqual(self.step(10,obs("global",10)).state,"WAIT_SENSOR")
    def test_positive_without_metric_not_absence(self):
        self.assertEqual(self.step(10,obs("global",10,True,position=None),obs("local",10)).state,"VERIFY_TARGET")
    def test_wrong_class_negative_invalid(self):
        self.assertEqual(observation_status(obs("local",10,class_name="dummy"),"local",10,self.cfg),"INVALID")
        self.assertEqual(self.step(10,None,obs("local",10,class_name="dummy")).state,"WAIT_SENSOR")
    def test_global_only_behind_wall(self):
        self.step(10,obs("global",10,True),obs("local",10))
        d=self.step(10.25,obs("global",10.25,True),obs("local",10.25))
        self.assertEqual((d.state,d.mode),("GLOBAL_APPROACH",NAV2))
        self.assertTrue(self.grid.line_free(d.goal,self.target))
    def test_local_positive_across_wall_nav_not_follow(self):
        dist=math.dist(self.robot[:2],self.target)
        bearing=math.atan2(self.target[1]-self.robot[1],self.target[0]-self.robot[0])
        self.step(10,None,obs("local",10,True,distance=dist,bearing=bearing),local_xy=self.target)
        d=self.step(10.2,None,obs("local",10.2,True,distance=dist,bearing=bearing),local_xy=self.target)
        self.assertEqual(d.mode,NAV2)
    def test_blind_preferred_inside_homography_polygon(self):
        plan=make_plan(self.search,self.robot,None,True,self.grid)
        self.assertEqual(plan[0].waypoint_id,"F_BEHIND")
        self.assertEqual(coverage_rank({"x":2.3,"y":1.3},self.search,True),0)
    def test_unreachable_and_occupied_waypoints_filtered(self):
        self.search["waypoints"].append(dict(id="WALL",x=1.5,y=.8,webcam_visibility="blind"))
        self.search["waypoints"].append(dict(id="OUTSIDE",x=7.,y=0.,webcam_visibility="blind"))
        plan=make_plan(self.search,self.robot,None,True,self.grid)
        self.assertNotIn("WALL",[p.waypoint_id for p in plan]);self.assertNotIn("OUTSIDE",[p.waypoint_id for p in plan])
    def test_unknown_occupied_and_rotated_origin(self):
        g=StaticGrid(3,3,1,(10,10,math.pi/2),[0,0,0,0,-1,0,0,0,100],0)
        self.assertEqual(g.cell(g.center((1,1))),(1,1));self.assertFalse(g.raw_free((1,1)));self.assertFalse(g.raw_free((2,2)))
    def test_initial_search_scan_reacquire(self):
        def neg(t):return obs("global",t),obs("local",t)
        self.assertEqual(self.step(10,*neg(10)).state,"SEARCH_PLAN")
        d=self.step(10.2,*neg(10.2));self.assertEqual(d.state,"SEARCH_WAYPOINT")
        self.assertTrue(self.fsm.search.arrived(11,True,d.tag))
        self.assertEqual(self.step(12,*neg(12)).state,"SEARCH_SCAN") # 1 post-arrival frame
        self.assertEqual(self.step(12.1,*neg(12)).state,"SEARCH_SCAN") # same frame ignored
        d2=self.step(12.3,*neg(12.3));self.assertEqual(d2.state,"SEARCH_WAYPOINT");self.assertNotEqual(d.tag,d2.tag)
        robot=(2.25,1.6,-math.pi/2);xy=self.target
        self.assertEqual(self.step(12.5,obs("global",12.5),obs("local",12.5,True,distance=.95,bearing=0),robot,local_xy=xy).state,"VERIFY_TARGET")
        d=self.step(12.7,obs("global",12.7),obs("local",12.7,True,distance=.95,bearing=0),robot,local_xy=xy)
        self.assertEqual((d.state,d.mode),("LOCAL_FOLLOW",FOLLOW));self.assertIsNone(self.fsm.search.started)
    def test_late_canceled_result_cannot_advance_new_plan(self):
        s=self.fsm.search;s.begin(10,self.robot,None,True,self.grid);tag=s.tag;s.clear();s.begin(12,self.robot,None,True,self.grid)
        self.assertFalse(s.arrived(13,True,tag));self.assertEqual(s.index,0)
    def test_search_timeout_latches_until_reacquire_or_restart(self):
        self.search["max_duration_sec"]=1
        self.step(10,obs("global",10),obs("local",10))
        self.assertEqual(self.step(12,obs("global",12),obs("local",12)).state,"SEARCH_EXHAUSTED")
        self.assertEqual(self.step(13,obs("global",13),obs("local",13)).state,"SEARCH_EXHAUSTED")
    def test_loss_and_ctrv_hint(self):
        robot=(2.25,1.6,-math.pi/2)
        self.step(10,None,obs("local",10,True,distance=.95,bearing=0),robot,local_xy=self.target)
        self.step(10.2,None,obs("local",10.2,True,distance=.95,bearing=0),robot,local_xy=self.target)
        self.assertEqual(self.step(10.4,obs("global",10.4),obs("local",10.4),robot).state,"TARGET_LOST")
        d=self.step(10.6,obs("global",10.6),obs("local",10.6),robot,prediction=(2.3,1.3))
        self.assertEqual(d.state,"SEARCH_PLAN");self.assertEqual(self.fsm.search.prediction,(2.3,1.3))
    def test_fake_target_route_not_teleported(self):
        prev=target_position("partition_loss",0)
        for i in range(1,380):
            p=target_position("partition_loss",i*.1);self.assertTrue(self.grid.line_free(prev,p));prev=p
        self.assertFalse(global_visible("partition_hidden",self.target,0))
        self.assertTrue(global_visible("partition_global",self.target,0))
