"""Drive one or two instructions through the simulator's existing case observer."""

from time import monotonic


class Episode:
    def __init__(self, return_case=None):
        self.return_case = return_case
        self.legs = []

    def execute(self, observer, config):
        try:
            observer.execute(config)
        finally:
            self._record(observer)
        if self.return_case is None:
            return

        # Both legs share the process, clock, scene and contact recorder. Action status
        # messages can still contain the first goal because the topic has durable history.
        observer.previous_goals.update(observer.status)
        observer.status.clear()
        observer.accepted_at.clear()
        observer.finished_at.clear()
        observer.replies.clear()
        observer.raw_intent = observer.safe_intent = None
        observer.arrival_sim_s = None
        observer.outcome = ''
        observer.max_displacement_m = 0.0
        observer.case = self.return_case
        observer.goal = self.return_case.goal
        observer.deadline = monotonic() + config.case_timeout_wall_s
        observer.trajectory = [] if observer.trajectory is not None else None
        try:
            observer.execute_instruction(config)
        finally:
            self._record(observer)

    def _record(self, observer):
        self.legs.append({
            'case_id': observer.case.id,
            'instruction': observer.case.instruction,
            'goal': observer.case.goal,
            'goal_place': observer.case.destination,
            'requested_sim_s': observer.requested_sim_s,
            'observed_until_sim_s': observer.stamp if observer.odom is not None else None,
            **observer.metrics(),
        })
