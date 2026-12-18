"""Stream the RTX viewport to an MP4 while the simulation runs."""
import ctypes
from queue import Full, Queue
import subprocess
from threading import Thread


class ViewportRecording:
    def __init__(self, path, ffmpeg, fps, crf):
        from omni.kit.viewport.utility import capture_viewport_to_buffer
        from omni.ui import TextureFormat

        self.path = path
        self.ffmpeg = ffmpeg
        self.fps = fps
        self.crf = crf
        self.capture = capture_viewport_to_buffer
        self.rgba = TextureFormat.RGBA8_UNORM
        self.frames = Queue(maxsize=8)
        self.pending = 0
        self.error = None
        self.worker = Thread(target=self.encode, name='isaac-video')
        self.worker.start()

    def schedule(self, viewport, index):
        if self.error or self.pending >= 4 or self.frames.full():
            return

        def receive(buffer, size, width, height, pixel_format):
            try:
                if pixel_format != self.rgba or size != width * height * 4:
                    raise ValueError(f'Unexpected viewport format {pixel_format} ({width}x{height}, {size} bytes)')
                pointer = ctypes.pythonapi.PyCapsule_GetPointer
                pointer.argtypes = (ctypes.py_object, ctypes.c_char_p)
                pointer.restype = ctypes.c_void_p
                address = pointer(buffer, None)
                if not address:
                    raise ValueError('The viewport returned an empty image')
                frame = ctypes.string_at(address, size)
                self.frames.put_nowait((index, width, height, frame))
            except Full:
                pass
            except (TypeError, ValueError) as exc:
                self.error = exc
            finally:
                self.pending -= 1

        self.pending += 1
        self.capture(viewport, receive)

    def encode(self):
        process = None
        temporary = self.path.with_suffix('.part.mp4')
        previous = None
        last_index = -1
        try:
            while (item := self.frames.get()) is not None:
                index, width, height, frame = item
                if index <= last_index:
                    continue
                if process is None:
                    dimensions = (width, height)
                    command = [
                        self.ffmpeg, '-nostdin', '-loglevel', 'error', '-y',
                        '-f', 'rawvideo', '-pixel_format', 'rgba', '-video_size', f'{width}x{height}',
                        '-framerate', str(self.fps), '-i', 'pipe:0', '-an',
                        '-pix_fmt', 'yuv420p', '-c:v', 'libx264', '-preset', 'veryfast',
                        '-crf', str(self.crf), '-threads', '2', str(temporary),
                    ]
                    process = subprocess.Popen(command, stdin=subprocess.PIPE)
                if dimensions != (width, height):
                    raise ValueError('Viewport resolution changed while recording')
                # Fill gaps from delayed/dropped readbacks so the video follows simulation time.
                for _ in range(last_index + 1, index):
                    process.stdin.write(previous if previous is not None else frame)
                process.stdin.write(frame)
                previous, last_index = frame, index
        except (OSError, ValueError) as exc:
            self.error = exc
        finally:
            if process is not None:
                try:
                    process.stdin.close()
                    if process.wait() == 0 and previous is not None:
                        temporary.replace(self.path)
                    elif self.error is None:
                        self.error = RuntimeError('FFmpeg could not finish the MP4')
                except OSError as exc:
                    self.error = exc

    def close(self, app):
        for _ in range(8):
            if not self.pending or not app.is_running():
                break
            app.update()
        while self.worker.is_alive():
            try:
                self.frames.put(None, timeout=0.1)
            except Full:
                continue
            break
        self.worker.join()
        if self.error:
            print(f'Video recording error: {self.error}', flush=True)
        if self.path.is_file():
            print(f'Video saved: {self.path}', flush=True)
        elif self.error is None:
            print('Video recording finished without any captured frames', flush=True)
