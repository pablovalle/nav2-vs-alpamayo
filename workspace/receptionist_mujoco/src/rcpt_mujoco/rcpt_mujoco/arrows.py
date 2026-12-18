"""Translate held keys into body-frame walking commands."""
from time import monotonic


class ArrowDrive:
    def __init__(self, robot):
        # Leave room for the boost within the walking policies' stable range.
        self.forward = (.28, .48) if robot == 'go2' else (.34, .75)
        self.forward_boost = 1.5 if robot == 'go2' else 2.
        self.reverse = (.20, .30)
        self.turn = (.35, .50) if robot == 'go2' else (.35, .60)
        self.axes = [(0, 0.), (0, 0.)]

    def command(self, up, down, left, right, boost=False, *, now=None):
        now = monotonic() if now is None else now
        travel = int(up) - int(down)
        turn = int(left) - int(right)
        velocity = self._axis(0, travel, self.forward if travel > 0 else self.reverse, now)
        if boost:
            velocity *= self.forward_boost if travel > 0 else 1.5
        return (velocity, 0., self._axis(1, turn, self.turn, now))

    def _axis(self, index, direction, speeds, now):
        last, since = self.axes[index]
        if direction != last:
            since = now
            self.axes[index] = (direction, since)
        if not direction:
            return 0.
        t = min(now - since, 1.)
        start, limit = speeds
        return direction * (start + (limit - start) * t * t * (3. - 2. * t))
