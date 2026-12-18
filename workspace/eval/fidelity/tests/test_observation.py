"""Arrival stability must be observed equally on fast and slow simulators."""
import ast
from pathlib import Path
import unittest


class ObservationTest(unittest.TestCase):
    def method(self):
        path=Path(__file__).resolve().parents[3]/'environments/hall_mu/navigation/validate.py'
        observer=next(n for n in ast.parse(path.read_text()).body if isinstance(n,ast.ClassDef) and n.name=='Observer')
        method=next(n for n in observer.body if isinstance(n,ast.FunctionDef) and n.name=='observe_after_action')
        scope={};exec(compile(ast.Module(body=[method],type_ignores=[]),str(path),'exec'),scope)
        return scope['observe_after_action']

    def test_slow_renderer_receives_same_simulated_observation(self):
        for delta in (.25,1.):
            class Clock:
                sim_time=10.
                def wait(self,predicate,timeout):
                    for _ in range(60):
                        self.sim_time+=delta
                        if predicate():return True
                    return False
            clock=Clock();self.method()(clock)
            self.assertEqual(clock.sim_time,12.)

    def test_stalled_clock_is_an_explicit_failure(self):
        class Clock:
            sim_time=10.
            def wait(self,predicate,timeout):return False
        with self.assertRaisesRegex(TimeoutError,'Simulation clock'):
            self.method()(Clock())


if __name__=='__main__':unittest.main()
