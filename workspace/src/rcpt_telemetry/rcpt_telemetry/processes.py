"""Per-process RAM, swap and CPU for the resources event (memory is the limit on the Orin: llama-server, pocket_server
and nemo_server above all). psutil only; swap per process from /proc/PID/status (VmSwap), which needs no more rights than
the process's RSS (psutil's memory_full_info reads smaps, slower and ptrace-guarded).

Sees what the PID namespace shows: on the Orin the `rcpt` container runs with --pid host (scripts/orin.sh), so the
llama-server on the host and the ASR/TTS servers in their own containers are visible from it."""
from __future__ import annotations

import os
import socket

import psutil

WATCH = ('llama-server', 'pocket_server', 'nemo_server', 'piper_server', 'ahotts_server', 'openai_proxy')
MB = 1024 * 1024


def label(name: str, cmdline: list[str], watch=WATCH) -> str:
    """A short name for a process: the watched name it matches, a ROS node's name (`__node:=`), the script a Python
    process runs, else its executable name."""
    joined = ' '.join(cmdline)
    for w in watch:
        if w in name or w in joined:
            return w
    for arg in cmdline:
        if arg.startswith('__node:='):
            return arg.split(':=', 1)[1]
    if name.startswith('python') and len(cmdline) > 1:
        script = next((a for a in cmdline[1:] if not a.startswith('-')), '')
        if script:
            return os.path.basename(script)
    return name


def swap_mb(pid: int) -> float | None:
    try:
        with open(f'/proc/{pid}/status') as f:
            for line in f:
                if line.startswith('VmSwap:'):
                    return int(line.split()[1]) / 1024
    except (OSError, ValueError, IndexError):
        pass
    return None


def pick(procs: list[dict], top: int) -> list[dict]:
    """The watched processes plus the `top` largest others by RSS + swap."""
    watched = [p for p in procs if p['watched']]
    others = sorted((p for p in procs if not p['watched']),
                    key=lambda p: -(p['rss_mb'] + (p['swap_mb'] or 0.0)))[:max(0, top)]
    return watched + others


class ProcessSampler:
    def __init__(self, watch=WATCH, top: int = 8):
        self.watch, self.top = tuple(watch), top
        self.host = socket.gethostname()
        psutil.cpu_percent(None)

    def sample(self) -> dict:
        """Totals and the chosen processes. A process's cpu_percent is over the time since the previous sample (0 the
        first time psutil sees it); 100 = one core."""
        procs = []
        for p in psutil.process_iter(['pid', 'name', 'cmdline', 'memory_info']):
            try:
                info = p.info
                mem = info['memory_info']
                if mem is None:
                    continue
                cmd = info['cmdline'] or []
                name = info['name'] or ''
                lab = label(name, cmd, self.watch)
                procs.append({'pid': info['pid'], 'label': lab, 'watched': lab in self.watch,
                              'cpu_percent': round(p.cpu_percent(None), 1), 'rss_mb': round(mem.rss / MB, 1),
                              'swap_mb': None if (s := swap_mb(info['pid'])) is None else round(s, 1)})
            except (psutil.NoSuchProcess, psutil.AccessDenied, psutil.ZombieProcess):
                continue
        vm, sw = psutil.virtual_memory(), psutil.swap_memory()
        return {'host': self.host, 'cpu_percent': psutil.cpu_percent(None), 'cpu_count': psutil.cpu_count(),
                'ram_used_mb': round((vm.total - vm.available) / MB), 'ram_available_mb': round(vm.available / MB),
                'ram_total_mb': round(vm.total / MB), 'swap_used_mb': round(sw.used / MB),
                'swap_total_mb': round(sw.total / MB), 'processes': pick(procs, self.top)}
