import os

from rcpt_telemetry.processes import ProcessSampler, label, pick, swap_mb


def test_label():
    assert label('llama-server', ['/x/llama-server', '--port', '8080']) == 'llama-server'
    assert label('python3', ['python3', '/m/tts_src/pocket_server.py', '--port', '8083']) == 'pocket_server'
    assert label('python3', ['/usr/bin/python3', '/ws/install/rcpt_asr/lib/rcpt_asr/asr_node', '--ros-args',
                             '-r', '__node:=asr']) == 'asr'
    assert label('python3', ['python3', '-u', 'eval/thing.py']) == 'thing.py'
    assert label('rko_lio_node', ['rko_lio_node']) == 'rko_lio_node'


def test_pick_keeps_watched_and_top():
    procs = [{'label': 'llama-server', 'watched': True, 'rss_mb': 10.0, 'swap_mb': None}] + [
        {'label': f'p{i}', 'watched': False, 'rss_mb': float(i), 'swap_mb': 0.0} for i in range(5)]
    out = pick(procs, 2)
    assert [p['label'] for p in out] == ['llama-server', 'p4', 'p3']


def test_sample_sees_this_process():
    assert swap_mb(os.getpid()) is not None
    s = ProcessSampler(top=1000).sample()
    assert s['ram_total_mb'] > 0 and s['host']
    assert any(p['pid'] == os.getpid() for p in s['processes'])
