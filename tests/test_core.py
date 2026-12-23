from pathlib import Path
import math
import unittest
from mini_common.config import load
from mini_common.contracts import Observation,usable
from mini_common.geometry import approach_goal,to_map
from mini_control.mission_fsm import MissionFSM as ActualFSM,HOLD,NAV2,FOLLOW
from mini_fake.partition_fixture import fixture
class MissionFSM(ActualFSM):
    def step(self,now,global_obs,local_obs,robot_pose,nav_ready=True,fault=False):
        grid,_,_=fixture(False)
        xy=to_map(robot_pose,local_obs.distance,local_obs.bearing) if robot_pose is not None and local_obs and local_obs.distance is not None and local_obs.bearing is not None else None
        return super().step(now,global_obs,local_obs,robot_pose,nav_ready,fault,grid,None,xy)
from mini_control.goal_manager import GoalManager
from mini_control.gate_math import gate_velocity
from mini_control.ctrv import MotionHistory
from mini_control.search_manager import SearchManager,plan_search,inside
from mini_navigation.follow_math import follow_velocity
ROOT=Path(__file__).resolve().parents[1]

def approx(actual,expected):
    return len(actual)==len(expected) and all(math.isclose(a,b,abs_tol=1e-7,rel_tol=1e-7) for a,b in zip(actual,expected))
def glob(t=10, **kw):
    d = dict(source='global', stamp=t, received=t, detected=True, confidence=0.9, frame='map', position=(2.0, 0.0))
    d.update(kw)
    return Observation(**d)

def loc(t=10, **kw):
    d = dict(source='local', stamp=t, received=t, detected=True, confidence=0.9, frame='base_link', distance=1.3, bearing=0.1, depth_stamp=t)
    d.update(kw)
    return Observation(**d)

def activate(f, source):
    f.enabled = True
    for t in (10.0, 10.2):
        g, l = (glob(t), None) if source == 'global' else (None, loc(t))
        d = f.step(t, g, l, (0.0, 0.0, 0.0))
    return d

class CoreTests(unittest.TestCase):
    def test_idle(self):
        cfg = load(ROOT / 'mini_bringup/config/system.yaml')
        assert MissionFSM(cfg).step(10, glob(), loc(), (0, 0, 0)).mode == HOLD

    def test_global(self):
        cfg = load(ROOT / 'mini_bringup/config/system.yaml')
        assert activate(MissionFSM(cfg), 'global').mode == NAV2

    def test_local(self):
        cfg = load(ROOT / 'mini_bringup/config/system.yaml')
        assert activate(MissionFSM(cfg), 'local').mode == FOLLOW

    def test_same_frame_does_not_stabilize(self):
        cfg = load(ROOT / 'mini_bringup/config/system.yaml')
        f = MissionFSM(cfg)
        f.enabled = True
        for t in (10, 10.1, 10.2):
            assert f.step(t, glob(), None, (0, 0, 0)).mode == HOLD

    def test_both_local_priority(self):
        cfg = load(ROOT / 'mini_bringup/config/system.yaml')
        f = MissionFSM(cfg)
        f.enabled = True
        f.step(10, glob(), loc(), (0, 0, 0))
        assert f.step(10.2, glob(10.2), loc(10.2), (0, 0, 0)).mode == FOLLOW

    def test_handoff(self):
        cfg = load(ROOT / 'mini_bringup/config/system.yaml')
        f = MissionFSM(cfg)
        assert activate(f, 'global').mode == NAV2
        f.step(10.4, glob(10.4), loc(10.4), (0, 0, 0))
        assert f.step(10.6, glob(10.6), loc(10.6), (0, 0, 0)).mode == FOLLOW

    def test_loss(self):
        cfg = load(ROOT / 'mini_bringup/config/system.yaml')
        f = MissionFSM(cfg)
        activate(f, 'local')
        assert f.step(20, None, None, (0, 0, 0)).state == 'WAIT_SENSOR'

    def test_local_loss_global_fallback(self):
        cfg = load(ROOT / 'mini_bringup/config/system.yaml')
        f = MissionFSM(cfg)
        f.enabled = True
        for t in (10, 10.2):
            f.step(t, glob(t), loc(t), (0, 0, 0))
        assert f.step(10.4, glob(10.4), loc(10.4, detected=False), (0, 0, 0)).mode == NAV2

    def test_distance_hold_resume(self):
        cfg = load(ROOT / 'mini_bringup/config/system.yaml')
        f = MissionFSM(cfg)
        activate(f, 'local')
        assert f.step(10.4, None, loc(10.4, distance=0.62), (0, 0, 0)).state == 'HOLD_DISTANCE'
        assert f.step(10.6, None, loc(10.6, distance=1.0), (0, 0, 0)).mode == FOLLOW

    def test_no_pose(self):
        cfg = load(ROOT / 'mini_bringup/config/system.yaml')
        f = MissionFSM(cfg)
        f.enabled = True
        f.step(10, glob(), None, None)
        assert f.step(10.2, glob(10.2), None, None).state == 'WAIT_NAV'

    def test_nav_unavailable(self):
        cfg = load(ROOT / 'mini_bringup/config/system.yaml')
        f = MissionFSM(cfg)
        f.enabled = True
        f.step(10, glob(), None, (0, 0, 0), False)
        assert f.step(10.2, glob(10.2), None, (0, 0, 0), False).mode == HOLD

    def test_invalid(self):
        cfg = load(ROOT / 'mini_bringup/config/system.yaml')
        for obs in [glob(class_name='dummy'), glob(frame='odom'), glob(position=None), glob(confidence=0.1), loc(depth_stamp=9.0), loc(distance=float('nan')), loc(bearing=float('inf')), loc(target_id='other'), loc(detected=False)]:
            assert not usable(obs, 10, cfg)

    def test_stale(self):
        cfg = load(ROOT / 'mini_bringup/config/system.yaml')
        assert not usable(glob(), 12, cfg)

    def test_future(self):
        cfg = load(ROOT / 'mini_bringup/config/system.yaml')
        assert not usable(glob(11), 10, cfg)

    def test_goal(self):
        assert approx(approach_goal((0, 0, 0), (2, 0), 0.6), (1.4, 0, 0))
        assert approach_goal((0, 0, 0), (0.2, 0), 0.6) is None

    def test_goal_throttle(self):
        cfg = load(ROOT / 'mini_bringup/config/system.yaml')
        m = GoalManager(cfg)
        m.mark((1, 0, 0), 10)
        assert not m.should_send((2, 0, 0), 10.1, True)
        assert not m.should_send((1.1, 0, 0), 12, True)
        assert m.should_send((2, 0, 0), 12, True)

    def test_transform(self):
        assert approx(to_map((1, 2, math.pi / 2), 2, 0), (1, 4))

    def test_follow(self):
        cfg = load(ROOT / 'mini_bringup/config/system.yaml')
        assert follow_velocity(0.5, 0, cfg) == (0, 0)
        assert follow_velocity(2, 0, cfg)[0] == cfg['tracking']['max_linear_velocity']
        assert follow_velocity(1, 1, cfg)[0] == 0

    def test_gate_stop(self):
        cfg = load(ROOT / 'mini_bringup/config/system.yaml')
        for mode, ma, cmd, ca in [(0, 0, (1, 1), 0), (1, 1, (1, 1), 0), (2, 0, (1, 1), 1), (1, 0, None, 0), (1, 0, (math.nan, 0), 0)]:
            assert gate_velocity(mode, ma, cmd, ca, cfg) == (0, 0)

    def test_gate_limit(self):
        cfg = load(ROOT / 'mini_bringup/config/system.yaml')
        assert gate_velocity(1, 0, (9, 9), 0, cfg) == (0.1, 0.45)

    def test_ctrv_cv(self):
        search_cfg = load(ROOT / 'mini_bringup/config/fake_search.yaml')
        h = MotionHistory(search_cfg)
        h.add(1, 0, 0, 'global')
        h.add(2, 0.2, 0, 'global')
        assert approx(h.predict(3), (0.5, 0))

    def test_ctrv_turn(self):
        search_cfg = load(ROOT / 'mini_bringup/config/fake_search.yaml')
        h = MotionHistory(search_cfg)
        h.add(1, 0, 0, 'global')
        h.add(2, 0.2, 0, 'global')
        h.add(3, 0.2, 0.2, 'global')
        x, y = h.predict(4)
        assert x < 0.2 and y > 0.2

    def test_ctrv_source_switch(self):
        search_cfg = load(ROOT / 'mini_bringup/config/fake_search.yaml')
        h = MotionHistory(search_cfg)
        h.add(1, 0, 0, 'global')
        h.add(2, 0.5, 0, 'local')
        assert h.predict(2) == (0.5, 0)

    def test_ctrv_expiration(self):
        search_cfg = load(ROOT / 'mini_bringup/config/fake_search.yaml')
        h = MotionHistory(search_cfg)
        h.add(1, 0, 0, 'global')
        assert h.predict(20) is None

    def test_search_prioritizes_blind_spot(self):
        search_cfg = load(ROOT / 'mini_bringup/config/fake_search.yaml')
        assert inside((1, 0.4), search_cfg['webcam_coverage'])
        goals = plan_search(search_cfg, (0, 0, 0), (1, 0.4), True)
        assert goals[0][:2] == (0.5, -0.3)
        assert plan_search(search_cfg, (0, 0, 0), (1, 0.4), False)[0][:2] == (1.0, 0.4)

    def test_search_scan_sequence(self):
        search_cfg = load(ROOT / 'mini_bringup/config/fake_search.yaml')
        s = SearchManager(search_cfg)
        s.begin(10, (0, 0, 0), None, True)
        assert s.goal(10) == (0.5, -0.3, 0.0)
        s.arrived(11, True)
        assert s.goal(11.5) is None
        assert s.goal(12) == (0.5, -0.3, math.pi / 2)
        s.arrived(12, False)
        assert s.goal(12.1) == (0.5, -0.3, math.pi)

    def test_search_empty(self):
        search_cfg = load(ROOT / 'mini_bringup/config/fake_search.yaml')
        search_cfg['waypoints'] = []
        s = SearchManager(search_cfg)
        s.begin(10, (0, 0, 0), None, True)
        assert s.goal(10) is None and s.exhausted(10)

    def test_fault(self):
        cfg = load(ROOT / 'mini_bringup/config/system.yaml')
        f = MissionFSM(cfg)
        f.enabled = True
        assert f.step(10, glob(), loc(), (0, 0, 0), fault=True).mode == HOLD
