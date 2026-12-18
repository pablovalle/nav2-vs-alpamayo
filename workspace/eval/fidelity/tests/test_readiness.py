"""Renderer bootstrap must not consume the measured-localization watchdog."""
import ast
from pathlib import Path
from types import SimpleNamespace
import unittest


class ReadinessTest(unittest.TestCase):
    def methods(self,clock):
        path=Path(__file__).resolve().parents[3]/'src/rcpt_robot_interface/rcpt_robot_interface/localization_ready.py'
        node=next(n for n in ast.parse(path.read_text()).body if isinstance(n,ast.ClassDef) and n.name=='Ready')
        scope={'time':SimpleNamespace(monotonic=lambda:clock[0])}
        methods=[n for n in node.body if isinstance(n,ast.FunctionDef) and n.name in ('deadline','sensor_seen')]
        exec(compile(ast.Module(body=methods,type_ignores=[]),str(path),'exec'),scope)
        return scope

    def node(self):
        return SimpleNamespace(started_wall=0.,sensor_started_wall=None,bootstrap_timeout_s=300.,
                               localization_timeout_s=75.,get_logger=lambda:SimpleNamespace(info=lambda _:None))

    def test_slow_bootstrap_gets_original_localization_budget(self):
        clock=[120.];methods=self.methods(clock);node=self.node()
        self.assertGreater(methods['deadline'](node),clock[0])
        methods['sensor_seen'](node,None)
        self.assertEqual(methods['deadline'](node),195.)

    def test_missing_sensor_still_times_out(self):
        methods=self.methods([0.]);node=self.node()
        self.assertEqual(methods['deadline'](node),300.)

    def test_later_sensor_messages_do_not_extend_estimator_deadline(self):
        clock=[100.];methods=self.methods(clock);node=self.node()
        methods['sensor_seen'](node,None);clock[0]=170.;methods['sensor_seen'](node,None)
        self.assertEqual(methods['deadline'](node),175.)


if __name__=='__main__':unittest.main()
