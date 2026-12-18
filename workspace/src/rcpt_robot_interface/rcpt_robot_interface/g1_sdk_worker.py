#!/usr/bin/env python3
"""unitree_sdk2py LocoClient in its own process, driven over stdin/stdout by g1_bridge (no ROS imports here).

Why: on arm64 (the G1's Orin) the SDK's cyclonedds is built from source against /opt/cyclonedds's libddsc 0.10.2, while
rclpy loads ROS's libddsc 0.10.5 (built with iceoryx) under the same soname. One process can hold only one of them, so
the SDK cannot run inside a ROS node there. g1_bridge starts this script without ROS's LD_LIBRARY_PATH.

Protocol, one JSON list per line. In: ["fsm"] (answered with [code, fsm_id] on stdout), ["move", vx, vy, wz],
["stop"]. Moves and stops are not answered; only the latest pending one runs, so slow RPCs never build a backlog of
stale velocities. EOF on stdin = StopMove and exit.
Usage: g1_sdk_worker.py IFACE RPC_TIMEOUT_S
"""
import json
import sys
import threading


def main():
    iface, timeout = sys.argv[1], float(sys.argv[2])
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize
    from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
    ChannelFactoryInitialize(0, iface)
    client = LocoClient()
    client.SetTimeout(timeout)
    client.Init()

    cond = threading.Condition()
    state = {'cmd': None, 'eof': False}

    def reader():
        for line in sys.stdin:
            req = json.loads(line)
            if req[0] == 'fsm':
                print(json.dumps(list(client.GetFsmId())), flush=True)
                continue
            with cond:
                state['cmd'] = req
                cond.notify()
        with cond:
            state['eof'] = True
            cond.notify()

    threading.Thread(target=reader, daemon=True).start()
    while True:
        with cond:
            while state['cmd'] is None and not state['eof']:
                cond.wait()
            cmd, state['cmd'] = state['cmd'], None
            eof = state['eof']
        if cmd is not None:
            if cmd[0] == 'move':
                client.Move(*cmd[1:4])
            elif cmd[0] == 'stop':
                client.StopMove()
        if eof:
            client.StopMove()
            return


if __name__ == '__main__':
    main()
