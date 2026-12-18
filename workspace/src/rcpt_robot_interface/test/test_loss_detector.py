from rcpt_robot_interface.loss_detector import LossDetector


def feed(d, fits, step=1.0):
    return [d.update(f, i * step) for i, f in enumerate(fits)]


def test_good_fit_never_lost():
    assert feed(LossDetector(), [0.7] * 20) == [None] * 20


def test_lost_after_lost_s_below_limit():
    ev = feed(LossDetector(lost_s=3.0), [0.7, 0.3, 0.3, 0.3, 0.3])
    assert ev == [None, None, None, None, 'lost']      # below since t=1, 3 s later at t=4


def test_one_bad_scan_is_not_a_loss():
    assert 'lost' not in feed(LossDetector(), [0.7, 0.2, 0.7, 0.2, 0.7, 0.2, 0.7])


def test_hysteresis_between_lost_and_ok_fit():
    d = LossDetector(lost_fit=0.4, ok_fit=0.5, lost_s=2.0)
    assert feed(d, [0.3, 0.3, 0.3]) == [None, None, 'lost']
    assert d.update(0.45, 3.0) is None and d.lost      # above lost_fit but below ok_fit: still lost
    assert d.update(0.55, 4.0) == 'found' and not d.lost


def test_lost_again_needs_a_new_stretch():
    d = LossDetector(lost_s=2.0)
    feed(d, [0.3, 0.3, 0.3])
    d.update(0.6, 3.0)
    assert d.update(0.3, 4.0) is None and d.update(0.3, 5.0) is None and d.update(0.3, 6.0) == 'lost'


from rcpt_robot_interface.loss_detector import FitAverage   # noqa: E402


def avg(a, fits, step=1.0):
    return [a.update(f, i * step) for i, f in enumerate(fits)]


def test_average_halts_on_a_wrong_pose():
    a = FitAverage()
    assert avg(a, [0.01, 0.01, 0.01]) == [None, None, 'halt'] and a.halted      # 3 samples = min_samples


def test_average_needs_min_samples_and_ignores_one_bad_scan():
    assert avg(FitAverage(), [0.0, 0.0]) == [None, None]
    assert 'halt' not in avg(FitAverage(), [0.7, 0.0, 0.7, 0.0, 0.7, 0.0])      # mean ~0.35


def test_average_window_forgets_old_fits():
    a = FitAverage(window_s=3.0)
    avg(a, [0.0, 0.0, 0.5, 0.5, 0.5, 0.5, 0.5])         # at t=2 mean(0, 0, .5) = .17: no halt; the zeros leave the window
    assert not a.halted and a.mean == 0.5


def test_average_resumes_with_hysteresis():
    a = FitAverage(halt_fit=0.1, resume_fit=0.25, window_s=3.0)
    assert avg(a, [0.0, 0.0, 0.0]) == [None, None, 'halt']
    assert a.update(0.2, 3.0) is None and a.halted     # window t=0..3: mean .05
    assert a.update(0.6, 4.0) is None and a.halted     # window t=1..4 (0, 0, .2, .6): mean .2, still under resume_fit
    assert a.update(0.6, 5.0) == 'resume' and not a.halted   # window t=2..5 (0, .2, .6, .6): mean .35
