#!/usr/bin/env python3
"""unitree_sdk2py AudioClient in its own process, driven over stdin by the tts node (no ROS imports here).

Why: on the G1's Orin the SDK's cyclonedds (built against /opt/cyclonedds's libddsc 0.10.2) cannot share a process with
rclpy (ROS's libddsc 0.10.5 under the same soname); see rcpt_robot_interface/g1_sdk_worker.py, the same trick for
LocoClient. The node starts this script without ROS's LD_LIBRARY_PATH.

Protocol on stdin, binary: a header line, then its payload.
  b'P <stream_id> <n>\\n' + n bytes   PlayStream(app, stream_id, bytes)   (16 kHz mono s16le; the node paces it)
  b'S\\n'                              PlayStop(app)
  b'V <0-100>\\n'                      SetVolume(volume)
Errors go to stderr; EOF = PlayStop and exit.
Usage: g1_audio_worker.py IFACE APP_NAME
"""
import sys


def main():
    iface, app = sys.argv[1], sys.argv[2]
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize
    from unitree_sdk2py.g1.audio.g1_audio_client import AudioClient
    ChannelFactoryInitialize(0, iface)
    client = AudioClient()
    client.SetTimeout(5.0)
    client.Init()
    stdin = sys.stdin.buffer
    while True:
        header = stdin.readline()
        if not header:
            client.PlayStop(app)
            return
        parts = header.split()
        if parts[0] == b'P':
            data = stdin.read(int(parts[2]))
            ret, _ = client.PlayStream(app, parts[1].decode(), data)
            if ret != 0:
                print(f'PlayStream returned {ret}', file=sys.stderr, flush=True)
        elif parts[0] == b'S':
            client.PlayStop(app)
        elif parts[0] == b'V':
            ret = client.SetVolume(int(parts[1]))
            ret = ret[0] if isinstance(ret, tuple) else ret
            if ret != 0:
                print(f'SetVolume returned {ret}', file=sys.stderr, flush=True)


if __name__ == '__main__':
    main()
