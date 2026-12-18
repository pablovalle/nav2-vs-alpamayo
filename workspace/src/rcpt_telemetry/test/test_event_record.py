from types import SimpleNamespace

from rcpt_telemetry.node import event_record


def _msg(payload):
    return SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=12, nanosec=500_000_000)),
                           source='asr', kind='dropped', payload=payload)


def test_record():
    r = event_record(_msg('{"reason":"empty"}'))
    assert r['t'] == 12.5 and r['source'] == 'asr' and r['kind'] == 'dropped' and r['payload'] == {'reason': 'empty'}


def test_bad_payload_kept_raw():
    assert event_record(_msg('not json'))['payload_raw'] == 'not json'
    assert event_record(_msg(''))['payload'] == {}


def test_unstamped_uses_wall_clock():
    m = _msg('{}')
    m.header.stamp.sec = m.header.stamp.nanosec = 0
    r = event_record(m)
    assert r['t'] == r['wall_time'] > 0
