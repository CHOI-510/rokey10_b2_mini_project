#!/usr/bin/env python3
"""Run pure tests with unique run directory and per-case outcomes/durations."""
import datetime as dt
import io,json,os,sys,time,unittest,uuid,socket,subprocess
from pathlib import Path

class Tee:
    def __init__(self,*streams):self.streams=streams
    def write(self,s):
        for f in self.streams:f.write(s)
        self.flush()
    def flush(self):
        for f in self.streams:f.flush()

class MetricsResult(unittest.TextTestResult):
    def __init__(self,*a,**kw):
        super().__init__(*a,**kw);self.cases=[];self.started={}
    def startTest(self,test):
        self.started[test.id()]=time.monotonic();super().startTest(test)
    def _save(self,test,status,details=None):
        self.cases.append({"test":test.id(),"status":status,"duration_s":time.monotonic()-self.started.get(test.id(),time.monotonic()),"details":details})
    def addSuccess(self,test):super().addSuccess(test);self._save(test,"PASS")
    def addFailure(self,test,err):super().addFailure(test,err);self._save(test,"FAIL",self._exc_info_to_string(err,test))
    def addError(self,test,err):super().addError(test,err);self._save(test,"ERROR",self._exc_info_to_string(err,test))
    def addSkip(self,test,reason):super().addSkip(test,reason);self._save(test,"SKIP",reason)
    def addExpectedFailure(self,test,err):super().addExpectedFailure(test,err);self._save(test,"EXPECTED_FAILURE")
    def addUnexpectedSuccess(self,test):super().addUnexpectedSuccess(test);self._save(test,"UNEXPECTED_SUCCESS")
    def addSubTest(self,test,subtest,err):
        super().addSubTest(test,subtest,err)
        if err is not None:self._save(test,"SUBTEST_FAILURE",str(subtest)+": "+str(err[1]))

def main():
    name=dt.datetime.now(dt.timezone.utc).strftime("%Y%m%dT%H%M%S")+"_unit_"+uuid.uuid4().hex[:8]
    path=Path(os.environ.get("MINI_TEST_OUTPUT","experiments/unit_tests"))/name
    path.mkdir(parents=True,exist_ok=False)
    print(f"TEST_RECORD={path.resolve()}")
    t=time.monotonic();result=None;error=None
    try:revision=subprocess.check_output(["git","rev-parse","HEAD"],text=True,stderr=subprocess.DEVNULL,timeout=2).strip()
    except (OSError,subprocess.SubprocessError):revision=None
    with (path/"test.log").open("w",encoding="utf-8") as log:
        try:
            suite=unittest.defaultTestLoader.discover("tests")
            result=unittest.TextTestRunner(stream=Tee(sys.stderr,log),verbosity=2,resultclass=MetricsResult).run(suite)
        except BaseException as exc:error=str(exc);raise
        finally:
            summary={"run_kind":"unit","host":socket.gethostname(),"python":sys.version,"git_revision":revision,"runtime_s":time.monotonic()-t,"tests_run":result.testsRun if result else None,
                "passed":result.wasSuccessful() if result else False,"failures":len(result.failures) if result else None,
                "errors":len(result.errors) if result else None,"skips":len(result.skipped) if result else None,
                "cases":result.cases if result else [],"runner_error":error}
            (path/"summary.json").write_text(json.dumps(summary,ensure_ascii=False,indent=2))
    return 0 if result and result.wasSuccessful() else 1
if __name__=="__main__":sys.exit(main())
