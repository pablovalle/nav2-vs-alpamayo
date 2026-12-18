"""Read navigation rasters without simulator dependencies."""

from pathlib import Path

import numpy as np


def read_pgm(path: Path) -> np.ndarray:
    """Read the 8-bit binary PGM format used by the saved maps, in image row order."""
    with path.open('rb') as stream:
        def token():
            while byte := stream.read(1):
                if byte == b'#':
                    stream.readline()
                elif not byte.isspace():
                    break
            else:
                raise ValueError(f'incomplete PGM header in {path}')
            value = bytearray(byte)
            while byte := stream.read(1):
                if byte.isspace():
                    if byte == b'\r' and stream.peek(1)[:1] == b'\n':
                        stream.read(1)
                    return bytes(value)
                value.extend(byte)
            raise ValueError(f'incomplete PGM header in {path}')

        if token() != b'P5':
            raise ValueError(f'expected a binary PGM (P5) at {path}')
        width, height, maximum = int(token()), int(token()), int(token())
        if maximum != 255 or width < 1 or height < 1:
            raise ValueError(f'expected a nonempty 8-bit PGM at {path}')
        pixels = stream.read(width * height)
    if len(pixels) != width * height:
        raise ValueError(f'truncated PGM image at {path}')
    return np.frombuffer(pixels, dtype=np.uint8).reshape(height, width)
