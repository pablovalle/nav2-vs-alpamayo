import io
import os
import queue
import subprocess
import sys
import threading
import time
import urllib.parse
import urllib.request
import wave

import rclpy
from rclpy.time import Time
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool

from rcpt_msgs.msg import Say


def decode_wav(data: bytes):
    """(int16 numpy samples, sample rate) of a mono 16-bit wav."""
    import numpy as np
    with wave.open(io.BytesIO(data)) as w:
        if w.getsampwidth() != 2:
            raise ValueError(f'expected 16-bit wav, got {8 * w.getsampwidth()}-bit')
        pcm = np.frombuffer(w.readframes(w.getnframes()), dtype=np.int16)
        if w.getnchannels() > 1:
            pcm = pcm.reshape(-1, w.getnchannels())[:, 0]
        return pcm, w.getframerate()


def resample(pcm, rate: int, to: int):
    """Linear interpolation (speech, 22.05 -> 16 kHz for the G1 speaker); int16 in, int16 out."""
    import numpy as np
    if rate == to:
        return pcm
    t = np.arange(int(len(pcm) * to / rate)) * (rate / to)
    return np.interp(t, np.arange(len(pcm)), pcm.astype(np.float32)).astype(np.int16)


def apply_gain(pcm, gain: float, knee: float = 0.8):
    """int16 samples x gain; above `knee` of full scale a soft limiter (tanh, smooth at the knee) keeps peaks under
    full scale instead of clipping them. gain 1 returns the input unchanged."""
    import numpy as np
    if gain == 1.0:
        return pcm
    y = pcm.astype(np.float32) * (gain / 32768.0)
    mag = np.abs(y)
    over = mag > knee
    y[over] = np.sign(y[over]) * (knee + (1 - knee) * np.tanh((mag[over] - knee) / (1 - knee)))
    return np.clip(np.round(y * 32767.0), -32768, 32767).astype(np.int16)


class WorkerAudioClient:
    """The AudioClient calls G1Speaker uses, run in g1_audio_worker.py (a child process without ROS's libraries)."""

    def __init__(self, iface: str, app: str):
        env = dict(os.environ)
        env.pop('LD_LIBRARY_PATH', None)  # the system linker then finds the libddsc the SDK's cyclonedds was built on
        worker = os.path.join(os.path.dirname(os.path.realpath(__file__)), 'g1_audio_worker.py')
        self._proc = subprocess.Popen([sys.executable, worker, iface, app], env=env, stdin=subprocess.PIPE)

    def PlayStream(self, app: str, stream_id: str, data: bytes):
        self._proc.stdin.write(f'P {stream_id} {len(data)}\n'.encode() + data)
        self._proc.stdin.flush()
        return 0, None

    def PlayStop(self, app: str):
        self._proc.stdin.write(b'S\n')
        self._proc.stdin.flush()

    def SetVolume(self, volume: int):
        self._proc.stdin.write(f'V {int(volume)}\n'.encode())
        self._proc.stdin.flush()
        return 0, None


def make_audio_client(iface: str, app: str, logger):
    """The SDK's AudioClient in this process (amd64: the SDK wheel bundles its own libddsc), or in g1_audio_worker.py
    where it cannot share the process with rclpy (the Orin; same as g1_bridge's make_loco_client)."""
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize
    try:
        ChannelFactoryInitialize(0, iface)
    except Exception:  # the SDK raises a bare Exception
        logger.info('unitree SDK cannot share this process with rclpy: using g1_audio_worker.py')
        return WorkerAudioClient(iface, app)
    from unitree_sdk2py.g1.audio.g1_audio_client import AudioClient
    client = AudioClient()
    client.SetTimeout(5.0)
    client.Init()
    return client


class G1Speaker:
    """The G1's own speaker: AudioClient.PlayStream, 16 kHz mono s16, sent in ~0.5 s pieces as audio arrives and paced
    so the robot is never more than ~1 s ahead of real time (g1_control's audio/play_audio.py sent 1 s and slept 1 s;
    heard 2026-11-02)."""
    RATE = 16000
    APP = 'rcpt_tts'
    PIECE_S = 0.5
    AHEAD_S = 1.0

    def __init__(self, iface: str, logger, volume: int = -1):
        self.client = make_audio_client(iface, self.APP, logger)
        if volume >= 0:   # the robot's own speaker volume, 0-100; it keeps it until set again
            ret = self.client.SetVolume(min(100, int(volume)))
            ret = ret[0] if isinstance(ret, tuple) else ret
            if ret != 0:
                logger.warning(f'G1 SetVolume({volume}) returned {ret}')

    def play_stream(self, chunks, rate: int, interrupted) -> None:
        """chunks: int16 arrays at `rate`. Blocks until played; PlayStop early once interrupted() is true."""
        stream_id = str(int(time.time() * 1000))
        buf = b''
        sent_s, t0 = 0.0, time.monotonic()
        piece = int(self.PIECE_S * self.RATE) * 2

        def send(data: bytes):
            nonlocal sent_s
            ahead = sent_s - (time.monotonic() - t0)
            if ahead > self.AHEAD_S:
                time.sleep(ahead - self.AHEAD_S)
            ret, _ = self.client.PlayStream(self.APP, stream_id, data)
            if ret != 0:
                raise RuntimeError(f'PlayStream returned {ret}')
            sent_s += len(data) / (2 * self.RATE)

        for chunk in chunks:
            if interrupted():
                self.client.PlayStop(self.APP)
                return
            buf += resample(chunk, rate, self.RATE).astype('<i2').tobytes()
            while len(buf) >= piece:
                send(buf[:piece])
                buf = buf[piece:]
        if buf:
            send(buf)
        while not interrupted() and time.monotonic() - t0 < sent_s:   # let the robot finish before PlayStop
            time.sleep(0.02)
        self.client.PlayStop(self.APP)


def read_pcm_stream(response, rate: int, piece_s: float = 0.1):
    """int16 arrays of ~piece_s from a raw s16le HTTP body (the server's stream=1), until it ends."""
    import numpy as np
    want = max(2, int(rate * piece_s) * 2)
    rest = b''
    while True:
        data = response.read(want)
        if not data:
            break
        data, rest = rest + data, b''
        if len(data) % 2:
            data, rest = data[:-1], data[-1:]
        yield np.frombuffer(data, dtype='<i2')


class TtsNode(Node):
    """Speaks `dialogue/say`. Backends: `log` (prints only) and `tts_server` (alias `ahotts_server`): the HTTP server
    `make tts` runs (rcpt_tts/piper_server.py or ahotts_server.py, separate processes because both engines are GPL) played on
    this machine's speaker (`output: local`) or the G1's (`output: g1`; on the Orin through g1_audio_worker.py).
    With `stream` it asks the server for raw PCM as it is generated (pocket_server.py) and plays from the first chunk;
    servers that ignore it answer with a whole wav. Languages without a
    voice there (English) are only logged. A newer reply cuts the one still playing; a Say with `append` (the next
sentence of a streamed reply, rcpt_conversation) queues behind it instead: one thread synthesises in order while
another plays, so sentence 2 is synthesised while sentence 1 is heard. Publishes `tts/speaking`
    (latched Bool) while audio plays, so audio_in can stop listening to the robot itself."""

    def __init__(self):
        super().__init__('tts')
        self.declare_parameter('backend', 'log')            # log | tts_server (= ahotts_server, the old name)
        self.declare_parameter('url', 'http://127.0.0.1:8083')
        self.declare_parameter('languages', ['eu', 'es'])   # spoken by the server; others are only logged
        self.declare_parameter('output', 'local')           # local (sounddevice) | g1 (the robot's speaker)
        self.declare_parameter('device', 'pulse')           # local: sounddevice output; '' = ALSA default
        self.declare_parameter('g1_iface', '')              # g1: the robot-network NIC; '' = $ROBOT_IFACE, else enp2s0
        self.declare_parameter('timeout_s', 30.0)
        self.declare_parameter('stream', True)              # ask for stream=1 (pocket_server); others send a wav
        self.declare_parameter('gain', 1.0)                 # software gain on the samples (soft-limited near full scale)
        self.declare_parameter('g1_volume', -1)             # g1: the robot speaker's volume 0-100 at start; -1 = leave it
        self.backend = self.get_parameter('backend').value
        if self.backend == 'tts_server':
            self.backend = 'tts_server'
        if self.backend not in ('log', 'tts_server'):
            raise NotImplementedError(f'tts backend {self.backend!r} is not implemented (log | tts_server)')
        self.url = self.get_parameter('url').value.rstrip('/')
        self.languages = set(self.get_parameter('languages').value)
        self.device = self.get_parameter('device').value or None
        self.output = self.get_parameter('output').value
        if self.output not in ('local', 'g1'):
            raise ValueError(f'tts output {self.output!r}: local | g1')
        self.timeout_s = float(self.get_parameter('timeout_s').value)
        self.stream = bool(self.get_parameter('stream').value)
        self.gain = float(self.get_parameter('gain').value)
        self.create_subscription(Say, 'dialogue/say', self._on_say, 10)
        self._speaking_pub = self.create_publisher(Bool, 'tts/speaking',
                                                   QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._speak_until = 0.0   # time.monotonic() at which the current audio ends
        self._speaking = None
        self._set_speaking(False)
        if self.backend == 'tts_server':
            self.create_timer(0.05, lambda: self._set_speaking(time.monotonic() < self._speak_until))
            if self.output == 'g1':
                iface = self.get_parameter('g1_iface').value or os.environ.get('ROBOT_IFACE') or 'enp2s0'
                if iface == 'lo':
                    iface = 'enp2s0'   # desktop runs use ROBOT_IFACE=lo for ROS; the robot is still on the cable NIC
                self.speaker = G1Speaker(iface, self.get_logger(),
                                         volume=int(self.get_parameter('g1_volume').value))
            else:
                import sounddevice  # noqa: F401 - fail at start, not on the first reply
            self.jobs: queue.Queue = queue.Queue()     # (reply, Say) to synthesise, in order
            self.audio: queue.Queue = queue.Queue()    # (reply, Say, chunk queue, rate, t0, cached) to play, in order
            self._reply = 0                            # bumped by every new (non-append) reply: older work is dropped
            threading.Thread(target=self._synth_worker, daemon=True).start()
            threading.Thread(target=self._play_worker, daemon=True).start()
            self.get_logger().info(f'tts ready (backend=tts_server at {self.url}, speaks {sorted(self.languages)} '
                                   f'on {self.output}, gain {self.gain:g})')
        else:
            self.get_logger().info('tts ready (backend=log: prints instead of speaking)')

    def _set_speaking(self, on: bool):
        if on != self._speaking:
            self._speaking = on
            self._speaking_pub.publish(Bool(data=on))

    def _since(self, msg: Say) -> float:
        return (self.get_clock().now() - Time.from_msg(msg.header.stamp)).nanoseconds / 1e9

    def _on_say(self, msg: Say):
        self.get_logger().info(f'[{msg.language or "?"}] SAY{" +" if msg.append else ""} '
                               f'({self._since(msg):.2f}s after end of speech): {msg.text}')
        if self.backend == 'tts_server' and msg.text.strip() and msg.language in self.languages:
            if not msg.append:
                self._reply += 1   # the synth and play workers drop anything older and cut what is playing
            self.jobs.put((self._reply, msg))

    def _synth_worker(self):
        """Requests each sentence in order and hands its audio to the play worker as a queue of int16 chunks (None
        ends it): a streamed answer is passed on chunk by chunk as it arrives, a wav in one piece."""
        while True:
            reply, msg = self.jobs.get()
            if reply != self._reply:
                continue
            t0 = time.monotonic()
            chunks: queue.Queue = queue.Queue()
            try:
                query = {'language': msg.language, **({'stream': '1'} if self.stream else {})}
                req = urllib.request.Request(f'{self.url}/synthesize?' + urllib.parse.urlencode(query),
                                             data=msg.text.encode('utf-8'),
                                             headers={'Content-Type': 'text/plain; charset=utf-8'})
                with urllib.request.urlopen(req, timeout=self.timeout_s) as r:
                    cached = r.headers.get('X-Cached') == '1'
                    if r.headers.get('Content-Type', '').startswith('audio/L16'):
                        rate = int(r.headers['X-Sample-Rate'])
                        self.audio.put((reply, msg, chunks, rate, t0, cached))
                        for chunk in read_pcm_stream(r, rate):
                            if reply != self._reply:
                                break   # a newer reply: stop reading, the server stops on the closed socket
                            chunks.put(chunk)
                    else:
                        pcm, rate = decode_wav(r.read())
                        chunks.put(pcm)
                        if reply == self._reply:   # else a newer reply arrived while synthesising
                            self.audio.put((reply, msg, chunks, rate, t0, cached))
            except Exception as e:   # noqa: BLE001 - the robot keeps working silently
                self.get_logger().error(f'tts server failed ({e}); not spoken: {msg.text}')
            chunks.put(None)

    def _play_worker(self):
        while True:
            reply, msg, chunks, rate, t0, cached = self.audio.get()
            cut = lambda: reply != self._reply  # noqa: E731
            if cut():
                continue
            first = chunks.get()
            if first is None:
                continue
            self.get_logger().info(
                f'speaking: first audio {time.monotonic() - t0:.2f}s after the request{" (cached)" if cached else ""}, '
                f'{self._since(msg):.2f}s after end of speech')

            def pieces():
                chunk = first
                while chunk is not None and not cut():
                    yield apply_gain(chunk, self.gain)
                    chunk = chunks.get()

            self._speak_until = float('inf')   # tts/speaking stays on until playback ends
            self._set_speaking(True)
            try:
                if self.output == 'g1':
                    self.speaker.play_stream(pieces(), rate, interrupted=cut)
                else:
                    import sounddevice as sd
                    with sd.OutputStream(samplerate=rate, channels=1, dtype='int16', device=self.device) as out:
                        for chunk in pieces():
                            out.write(chunk.reshape(-1, 1))   # blocks while the device buffer is full
                        if cut():
                            out.abort()   # drop what is buffered; leaving the block otherwise plays it out
            except Exception as e:   # noqa: BLE001
                self.get_logger().error(f'playback failed: {e}')
            self._speak_until = time.monotonic()


def main(args=None):
    rclpy.init(args=args)
    node = TtsNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
