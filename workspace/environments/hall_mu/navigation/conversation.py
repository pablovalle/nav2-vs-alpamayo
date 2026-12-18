"""Capture spoken turns on simulation time and caption the hall replay locally."""
import json
import math
from pathlib import Path
import sys


def read_turns(path):
    if not path.is_file():
        return []
    turns = []
    with path.open(encoding='utf-8') as stream:
        for line in stream:
            turn = json.loads(line)
            if (turn['speaker'] not in ('user', 'robot') or not isinstance(turn['text'], str)
                    or not math.isfinite(turn['time_s']) or turn['time_s'] < 0):
                raise ValueError(f'Invalid conversation turn in {path}')
            if turn['text'].strip():
                turns.append(turn)
    return sorted(turns, key=lambda turn: turn['time_s'])


class ConversationOverlay:
    """Keep the most recent dialogue visible; never show future turns or telemetry."""
    def __init__(self, turns, fps):
        from PIL import ImageFont

        self.turns, self.fps = turns, fps
        self.cursor = 0
        self.panel = None
        self.size = None
        self.font = ImageFont.truetype('DejaVuSans.ttf', 19)

    def _lines(self, text, width):
        lines, current = [], ''
        for word in text.split():
            # Split very long tokens too, so no user text escapes the panel.
            if self.font.getlength(word) > width:
                if current:
                    lines.append(current)
                    current = ''
                chunk = ''
                for char in word:
                    if chunk and self.font.getlength(chunk + char) > width:
                        lines.append(chunk)
                        chunk = ''
                    chunk += char
                current = chunk
            elif current and self.font.getlength(current + ' ' + word) > width:
                lines.append(current)
                current = word
            else:
                current = (current + ' ' + word).strip()
        return lines + ([current] if current else [])

    def _panel(self, width, height):
        import numpy as np
        from PIL import Image, ImageDraw

        limit = max(1, min(6, (height // 2 - 24) // 25))
        blocks = []
        for turn in self.turns[max(0, self.cursor-4):self.cursor]:
            label = 'Tú: ' if turn['speaker'] == 'user' else 'Go2: '
            color = (151, 221, 255, 255) if turn['speaker'] == 'user' else (233, 255, 214, 255)
            blocks.append([(line, color) for line in self._lines(label + turn['text'], width-48)])
        rows = []
        for block in reversed(blocks):
            if len(block) + len(rows) > limit:
                if not rows:
                    rows = block[:limit]
                    rows[-1] = (rows[-1][0].rstrip() + '…', rows[-1][1])
                break
            rows = block + rows
        panel = Image.new('RGBA', (width, 24 + 25*len(rows)), (0, 0, 0, 195))
        draw = ImageDraw.Draw(panel)
        for i, (line, color) in enumerate(rows):
            draw.text((24, 9 + 25*i), line, font=self.font, fill=color)
        return np.asarray(panel)

    def apply(self, frame, index):
        import numpy as np

        before = self.cursor
        while self.cursor < len(self.turns) and self.turns[self.cursor]['time_s'] <= index/self.fps + 1e-9:
            self.cursor += 1
        if not self.cursor:
            return frame
        if self.panel is None or before != self.cursor or self.size != frame.shape[:2]:
            self.size = frame.shape[:2]
            self.panel = self._panel(frame.shape[1], frame.shape[0])
        panel = self.panel
        alpha = panel[:, :, 3:4].astype(np.float32)/255
        output = frame.copy()
        output[-len(panel):] = (frame[-len(panel):]*(1-alpha) + panel[:, :, :3]*alpha).astype(np.uint8)
        return output


def record(path, ros_args):
    import rclpy
    from rclpy.node import Node
    from rcpt_msgs.msg import Say, Transcript

    class Capture(Node):
        def __init__(self, stream):
            super().__init__('hall_conversation_capture')
            self.stream = stream
            self.create_subscription(Transcript, '/asr/transcript', lambda msg: self.turn('user', msg), 10)
            self.create_subscription(Say, '/dialogue/say', lambda msg: self.turn('robot', msg), 10)

        def turn(self, speaker, msg):
            if not msg.text.strip():
                return
            # Say.header is the triggering user stamp, not the response time.
            # Use reception on /clock for both speakers, retaining original stamps.
            self.stream.write(json.dumps(dict(time_s=self.get_clock().now().nanoseconds/1e9,
                speaker=speaker, text=msg.text, language=msg.language,
                stamp_ns=msg.header.stamp.sec*1_000_000_000 + msg.header.stamp.nanosec),
                ensure_ascii=False) + '\n')

    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('x', encoding='utf-8', buffering=1) as stream:
        rclpy.init(args=ros_args)
        node = Capture(stream)
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    record(Path(sys.argv[1]), sys.argv[2:])
