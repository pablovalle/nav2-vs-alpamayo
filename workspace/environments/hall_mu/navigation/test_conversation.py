"""Caption timing, original text and replay isolation without a simulator."""
import json
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).parent))
from conversation import ConversationOverlay, read_turns


def test_original_text_unicode_and_reception_time_are_preserved(tmp_path):
    path = tmp_path/'conversation.jsonl'
    turns = [dict(time_s=2., speaker='robot', text='¿Cafetería o máquinas expendedoras?', stamp_ns=1),
             dict(time_s=1., speaker='user', text='Tengo hambre. Gose naiz.', stamp_ns=1)]
    path.write_text(''.join(json.dumps(t, ensure_ascii=False)+'\n' for t in turns), encoding='utf-8')
    got = read_turns(path)
    assert got == turns[::-1]
    # Equal triggering header stamps must not collapse response timing.
    assert [t['time_s'] for t in got] == [1., 2.]


def test_caption_changes_at_simulation_frame_not_before():
    overlay = ConversationOverlay([dict(time_s=1., speaker='user', text='Llévame a la entrada.')], 50)
    frame = np.full((540, 960, 3), 100, np.uint8)
    np.testing.assert_array_equal(overlay.apply(frame, 49), frame)
    result = overlay.apply(frame, 50)
    assert not np.array_equal(result[-60:], frame[-60:])
    np.testing.assert_array_equal(result[:270], frame[:270])
    np.testing.assert_array_equal(frame, np.full_like(frame, 100))
    np.testing.assert_array_equal(overlay.apply(frame, 500), result)


def test_later_robot_turn_does_not_leak_into_earlier_frames():
    overlay = ConversationOverlay([dict(time_s=1., speaker='user', text='Tengo hambre.'),
        dict(time_s=3., speaker='robot', text='¿Prefieres ir a la cafetería o a las máquinas expendedoras?')], 50)
    frame = np.zeros((540, 960, 3), np.uint8)
    before = overlay.apply(frame, 149)
    assert overlay.cursor == 1
    after = overlay.apply(frame, 150)
    assert overlay.cursor == 2 and not np.array_equal(before, after)


def test_old_traces_without_conversation_still_render(tmp_path):
    assert read_turns(tmp_path/'absent.jsonl') == []


@pytest.mark.parametrize('bad', [dict(time_s=0, speaker='velocity', text='1 m/s'),
                                 dict(time_s=-1, speaker='user', text='Hello')])
def test_bad_event_is_rejected_not_silently_rendered(tmp_path, bad):
    path = tmp_path/'conversation.jsonl'
    path.write_text(json.dumps(bad)+'\n')
    with pytest.raises(ValueError):
        read_turns(path)
