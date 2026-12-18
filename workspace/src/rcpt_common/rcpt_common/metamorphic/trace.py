"""Simulator-neutral samples, in map coordinates and simulated seconds."""

import json
from pathlib import Path


class Trace:
    def __init__(self, path):
        self.stream = Path(path).open('w', encoding='utf-8')

    def sample(self, time_s, pose, *, contacts=(), clearance_steps=(), people=None):
        row = {
            'time_s': float(time_s),
            'pose': list(map(float, pose)),
            'contacts': list(contacts),
            'clearance_steps': clearance_steps,
            'people': people or {},
        }
        self.stream.write(json.dumps(row, allow_nan=False, separators=(',', ':')) + '\n')

    def close(self):
        self.stream.close()


def read_trace(path):
    with Path(path).open(encoding='utf-8') as stream:
        return [json.loads(line) for line in stream]
