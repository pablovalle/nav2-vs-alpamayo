from rcpt_robot_interface.route_log import downsample, path_length, plan_record

LINE = [(i * 0.1, 0.0) for i in range(51)]       # 5 m straight


def test_length():
    assert abs(path_length(LINE) - 5.0) < 1e-9 and path_length([(0, 0)]) == 0.0


def test_downsample_keeps_ends_and_spacing():
    d = downsample(LINE, 0.5)
    assert d[0] == LINE[0] and d[-1] == LINE[-1] and len(d) == 11


def test_downsample_short_paths_untouched():
    assert downsample([(0, 0), (1, 0)]) == [(0, 0), (1, 0)] and downsample([]) == []


def test_record_is_json_ready():
    import json
    r = plan_record(12.34567, 'entrance', (1.0, 2.0, 0.5), 0.0123, LINE)
    json.dumps(r)
    assert r['place'] == 'entrance' and r['fit'] == 0.012 and r['length_m'] == 5.0 and r['path'][-1] == [5.0, 0.0]
    assert plan_record(0, 'x', None, None, LINE)['pose'] is None and r['odom'] is None
    assert plan_record(0, 'x', None, None, LINE, odom=(1.23456, 0, 0))['odom'] == [1.235, 0, 0]
