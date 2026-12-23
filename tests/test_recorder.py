import csv,json,math,tempfile,unittest
from pathlib import Path
from mini_common.experiment import RunRecorder,stats

class Clock:
    t=100.
    def __call__(self):return self.t
class RecorderTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.clock=Clock()
        self.rec=RunRecorder(self.temp.name,"partition_hidden","fake",0.6,{"test":True},self.clock)
    def tearDown(self):
        self.rec.close();self.temp.cleanup()
    def put(self,kind,fields,t,stamp=100.):
        self.clock.t=100+t;self.rec.record(kind,100+t,stamp,fields)
    def mission(self,state,enabled,t):
        self.put("mission",dict(state=state,reason="",tracking_enabled=enabled,target_id="rc_car_1"),t)
    def test_session_unique_and_raw_csv(self):
        other=RunRecorder(self.temp.name,"partition_hidden","fake",.6,clock=self.clock)
        try:self.assertNotEqual(other.path,self.rec.path)
        finally:other.close()
        self.mission("IDLE",False,0);self.mission("WAIT_TARGET",True,1)
        self.mission("IDLE",False,5)
        with (self.rec.path/"mission.csv").open() as f:rows=list(csv.DictReader(f))
        self.assertEqual([r["trial_id"] for r in rows],["","T001","T001"])
        data=json.loads((self.rec.path/"trials.json").read_text())
        self.assertEqual(data[0]["duration_s"],4);self.assertEqual(data[0]["outcome"],"UNASSESSED")
    def test_repeated_trials_never_auto_success(self):
        for i in (1,5):
            self.mission("LOCAL_FOLLOW",True,i);self.mission("HOLD_DISTANCE",True,i+1);self.mission("IDLE",False,i+2)
        rows=json.loads((self.rec.path/"trials.json").read_text())
        self.assertEqual([x["trial_id"] for x in rows],["T001","T002"])
        self.assertTrue(all(x["outcome"]=="UNASSESSED" for x in rows))
    def test_mode_and_state_seconds(self):
        self.mission("SEARCH_WAYPOINT",True,1);self.put("mode",dict(mode=1,epoch=1,enabled=True,reason=""),1)
        self.mission("LOCAL_FOLLOW",True,3);self.put("mode",dict(mode=2,epoch=2,enabled=True,reason=""),3)
        self.mission("IDLE",False,5)
        r=self.rec.trials[0]
        self.assertEqual(r["state_seconds"]["SEARCH_WAYPOINT"],2.)
        self.assertEqual(r["mode_seconds"]["2"],2.)
    def test_unique_observation_samples(self):
        self.mission("LOCAL_FOLLOW",True,1);self.put("mode",dict(mode=2,epoch=1,enabled=True,reason=""),1)
        row=dict(source="local",usable=True,distance_m=.8)
        self.put("observation",row,2,101.8);self.put("observation",row,2.1,101.8)
        self.put("observation",dict(source="local",usable=False,distance_m=9.),2.2,102.2)
        self.mission("IDLE",False,3)
        r=self.rec.trials[0];self.assertEqual(r["follow_distance_samples"],1);self.assertAlmostEqual(r["observed_follow_distance_mae_m"],.2)
    def test_search_reacquisition(self):
        self.mission("SEARCH_PLAN",True,1);self.put("estimate",{"valid":False},2)
        self.put("estimate",{"valid":True},4);self.mission("IDLE",False,5)
        self.assertEqual(self.rec.trials[0]["first_search_reacquired_s"],3)
    def test_runtime_stats_and_missing_values(self):
        self.mission("VERIFY_TARGET",True,1)
        r=dict(source="local_rgb",event="frame_process",status="unavailable",duration_ms=math.nan,payload_bytes=0)
        self.put("runtime",r,2);self.put("runtime",{**r,"duration_ms":20},2.5)
        self.mission("IDLE",False,3)
        data=self.rec.trials[0]["runtime_groups"]["local_rgb:frame_process"]
        self.assertEqual(data["received_rate_hz"],2)
        self.assertEqual(data["duration_ms"]["n"],1)
        self.assertEqual(data["duration_ms"]["mean"],20)
        self.assertEqual(stats([math.nan])["mean"],None)
    def test_fault_and_interrupted_shutdown(self):
        self.mission("WAIT_TARGET",True,1);self.put("health",{"fault":True},2)
        self.rec.close()
        self.assertEqual(self.rec.trials[0]["termination"],"recorder_shutdown")
        self.assertTrue(self.rec.trials[0]["fault_seen"])
        self.assertTrue(json.loads((self.rec.path/"session_summary.json").read_text())["closed"])
    def test_active_checkpoint(self):
        self.mission("SEARCH_PLAN",True,1);self.clock.t=105;self.rec.checkpoint()
        d=json.loads((self.rec.path/"session_summary.json").read_text())
        self.assertEqual(d["active_trial"]["duration_s"],4)
        self.assertEqual(d["completed_trials"],[])

    def test_vision_latency_events_preserved_in_trial_summary(self):
        self.mission("VERIFY_TARGET",True,1)
        self.put("runtime",dict(source="local_rgb",event="frame_drop",status="overwritten",detail='{"overwritten":1}'),2)
        self.put("runtime",dict(source="local_rgb",event="frame_queue_wait",status="ok",duration_ms=42.,capture_age_ms=100.),2.1)
        self.put("runtime",dict(source="local_rgb",event="rgb_depth_pair",status="outside_bounds",rgb_depth_skew_ms=450.),2.2)
        self.mission("IDLE",False,3)
        data=self.rec.trials[0]["runtime_groups"]
        self.assertEqual(data["local_rgb:frame_drop"]["statuses"],{"overwritten":1})
        self.assertEqual(data["local_rgb:frame_queue_wait"]["duration_ms"]["mean"],42.)
        self.assertEqual(data["local_rgb:frame_queue_wait"]["capture_age_ms"]["p95"],100.)
        self.assertEqual(data["local_rgb:rgb_depth_pair"]["rgb_depth_skew_ms"]["max"],450.)
