"""Action ordering regression: cancellation must finish before replacement.

Run with ROS Python available; importing the shell creates no ROS node or DDS.
The futures deliberately separate acceptance, cancellation and terminal result.
"""
from concurrent.futures import Future
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

try:
    from rcpt_dialogue.node import DialogueNode
except ModuleNotFoundError as exc:
    if exc.name not in ('rclpy', 'geometry_msgs', 'rcpt_msgs'):
        raise
    raise unittest.SkipTest('ROS Python messages are needed for the action shell') from exc


class Handle:
    def __init__(self, accepted=True):
        self.accepted = accepted
        self.result = Future()
        self.cancelled = False

    def get_result_async(self):
        return self.result

    def cancel_goal_async(self):
        self.cancelled = True

    def finish(self, success=False):
        self.result.set_result(SimpleNamespace(result=SimpleNamespace(success=success)))


class Client:
    def __init__(self):
        self.requests = []

    def server_is_ready(self):
        return True

    def send_goal_async(self, goal):
        future = Future()
        self.requests.append((goal.destination, future))
        return future


class DispatchTest(unittest.TestCase):
    def setUp(self):
        self.node = DialogueNode.__new__(DialogueNode)
        self.node._goals = {}
        self.node._cancelled = set()
        self.node._cancelling = set()
        self.node._deferred_guide = None
        self.node._escort = Client()
        self.node._fsm = Mock()
        self.node._now = lambda: 0.
        self.node._run = Mock()

    def accept(self, index=0, accepted=True):
        handle = Handle(accepted)
        self.node._escort.requests[index][1].set_result(handle)
        return handle

    def test_wait_for_terminal_result_not_only_cancel_request(self):
        n = self.node
        n._start_guide(1, 'main')
        old = self.accept()
        n._cancel_guide(1)
        n._start_guide(2, 'parking')
        self.assertTrue(old.cancelled)
        self.assertEqual(len(n._escort.requests), 1)
        old.finish()
        self.assertEqual([p for p, _ in n._escort.requests], ['main', 'parking'])

    def test_cancel_before_acceptance_still_waits_for_result(self):
        n = self.node
        n._start_guide(1, 'main')
        n._cancel_guide(1)
        n._start_guide(2, 'parking')
        old = self.accept()
        self.assertTrue(old.cancelled)
        self.assertEqual(len(n._escort.requests), 1)
        old.finish()
        self.assertEqual(len(n._escort.requests), 2)

    def test_stop_removes_replacement_while_cancellation_is_pending(self):
        n = self.node
        n._start_guide(1, 'main')
        old = self.accept()
        n._cancel_guide(1)
        n._start_guide(2, 'parking')
        n._cancel_guide(2)
        old.finish()
        self.assertEqual(len(n._escort.requests), 1)
        self.assertFalse(n._cancelling)
        self.assertIsNone(n._deferred_guide)

    def test_second_correction_replaces_only_the_waiting_goal(self):
        n = self.node
        n._start_guide(1, 'main')
        old = self.accept()
        n._cancel_guide(1)
        n._start_guide(2, 'parking')
        n._cancel_guide(2)
        n._start_guide(3, 'reception')
        old.finish()
        self.assertEqual([p for p, _ in n._escort.requests], ['main', 'reception'])

    def test_rejection_of_old_goal_releases_replacement(self):
        n = self.node
        n._start_guide(1, 'main')
        n._cancel_guide(1)
        n._start_guide(2, 'parking')
        self.accept(accepted=False)
        self.assertEqual([p for p, _ in n._escort.requests], ['main', 'parking'])
        self.assertFalse(n._cancelling)
        self.assertFalse(n._cancelled)


if __name__ == '__main__':
    unittest.main()
