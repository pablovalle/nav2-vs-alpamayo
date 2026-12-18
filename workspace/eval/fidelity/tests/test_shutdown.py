"""A launcher exiting must not leave a ROS process in the trial's group."""
import ast
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import unittest


class ShutdownTest(unittest.TestCase):
    @unittest.skipUnless(Path('/proc').is_dir(), 'Linux process-group regression')
    def test_child_ignoring_shutdown_is_killed_after_launcher_exits(self):
        root=Path(__file__).resolve().parents[3]
        path=root/'receptionist_mujoco/src/rcpt_mujoco/rcpt_mujoco/case_runner.py'
        definition=next(n for n in ast.parse(path.read_text()).body if isinstance(n,ast.FunctionDef) and n.name=='_stop_launch')
        scope=dict(os=os,Path=Path,signal=signal,subprocess=subprocess,time=time)
        exec(compile(ast.Module(body=[definition],type_ignores=[]),str(path),'exec'),scope)
        child='import signal,time; signal.signal(signal.SIGINT,signal.SIG_IGN); signal.signal(signal.SIGTERM,signal.SIG_IGN); print("ready",flush=True); time.sleep(120)'
        parent='import subprocess,sys,time; p=subprocess.Popen([sys.executable,"-c",'+repr(child)+'],stdout=subprocess.PIPE,text=True); p.stdout.readline(); print(p.pid,flush=True); time.sleep(120)'
        process=subprocess.Popen([sys.executable,'-c',parent],start_new_session=True,stdout=subprocess.PIPE,stderr=subprocess.DEVNULL,text=True)
        try:
            pid=int(process.stdout.readline())
            scope['_stop_launch'](process)
            process.wait(timeout=2)
            stat=Path('/proc')/str(pid)/'stat'
            self.assertTrue(not stat.exists() or stat.read_text().rsplit(')',1)[1].split()[0]=='Z')
        finally:
            try:os.killpg(process.pid,signal.SIGKILL)
            except ProcessLookupError:pass
            process.wait(timeout=2)
            process.stdout.close()


if __name__=='__main__':unittest.main()
