import json
import math

import numpy as np

from rcpt_common.events import event_json


def test_plain_json():
    out = json.loads(event_json({'a': 1, 'b': 'ñ', 'c': [1.5, None], 'd': {'x': True}}))
    assert out == {'a': 1, 'b': 'ñ', 'c': [1.5, None], 'd': {'x': True}}


def test_numpy_and_non_finite():
    out = json.loads(event_json({'f': np.float32(0.5), 'i': np.int64(3), 'arr': np.array([1.0, 2.0]),
                                 'nan': math.nan, 'inf': [math.inf], 'tup': (1, 2)}))
    assert out == {'f': 0.5, 'i': 3, 'arr': [1.0, 2.0], 'nan': None, 'inf': [None], 'tup': [1, 2]}


def test_unknown_becomes_str():
    class Thing:
        def __str__(self):
            return 'thing'
    assert json.loads(event_json({'t': Thing()})) == {'t': 'thing'}
