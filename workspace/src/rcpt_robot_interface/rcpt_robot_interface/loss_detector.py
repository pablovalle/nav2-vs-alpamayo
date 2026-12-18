"""When is localisation lost? A scan-to-map fit (pose_search.FitScorer) below `lost_fit` for `lost_s` seconds in a row;
it is found again once the fit is back at `ok_fit` or more (hysteresis, so one bad scan or a fit hovering around the
limit does not flip the state). Pure logic, no ROS."""


class LossDetector:
    def __init__(self, lost_fit: float = 0.4, ok_fit: float = 0.5, lost_s: float = 3.0):
        self.lost_fit, self.ok_fit, self.lost_s = lost_fit, ok_fit, lost_s
        self.lost = False
        self._below_since = None

    def update(self, fit: float, now: float) -> str | None:
        """Feeds one fit measured at time `now` (s). Returns 'lost' or 'found' when the state changes, else None."""
        if self.lost:
            if fit >= self.ok_fit:
                self.lost, self._below_since = False, None
                return 'found'
            return None
        if fit >= self.lost_fit:
            self._below_since = None
            return None
        if self._below_since is None:
            self._below_since = now
        if now - self._below_since >= self.lost_s:
            self.lost = True
            return 'lost'
        return None


class FitAverage:
    """Halt rule: the rolling mean of the fit over the last `window_s` seconds is below `halt_fit` -> halted (the robot
    must stop and no escort may run); back to normal once the mean is `resume_fit` or more. At least `min_samples` fits
    in the window before judging (one bad scan never halts). Faster and blunter than LossDetector: a robot walking on a
    wrong pose (fit ~1 %) drives into walls, so this one acts, where LossDetector only reports."""

    def __init__(self, halt_fit: float = 0.10, resume_fit: float = 0.25, window_s: float = 3.0, min_samples: int = 3):
        self.halt_fit, self.resume_fit, self.window_s, self.min_samples = halt_fit, resume_fit, window_s, min_samples
        self.halted = False
        self._samples: list[tuple[float, float]] = []

    @property
    def mean(self) -> float | None:
        return sum(f for _, f in self._samples) / len(self._samples) if self._samples else None

    def update(self, fit: float, now: float) -> str | None:
        """Feeds one fit measured at `now` (s). Returns 'halt' or 'resume' when the state changes, else None."""
        self._samples = [(t, f) for t, f in self._samples if now - t <= self.window_s] + [(now, fit)]
        if len(self._samples) < self.min_samples:
            return None
        mean = self.mean
        if not self.halted and mean < self.halt_fit:
            self.halted = True
            return 'halt'
        if self.halted and mean >= self.resume_fit:
            self.halted = False
            return 'resume'
        return None
