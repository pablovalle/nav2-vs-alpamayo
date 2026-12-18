"""Minimal OpenAI-compatible chat-completions client (stdlib only); stream() reads server-sent events."""
from __future__ import annotations

import json
import os
import time
import urllib.error
import urllib.request
from pathlib import Path


def load_api_key(env: str, path: str) -> str:
    """The key from the environment variable `env`, else from the file `path` (its whole content), else ''."""
    if env and os.environ.get(env):
        return os.environ[env].strip()
    if path:
        p = Path(path).expanduser()
        if p.is_file():
            return p.read_text().strip()
    return ''


class ChatClient:
    def __init__(self, base_url: str, api_key: str, model: str, options: dict | None = None):
        self.url = base_url.rstrip('/') + '/chat/completions'
        self.api_key, self.model, self.options = api_key, model, options or {}

    def _request(self, body: dict) -> urllib.request.Request:
        data = json.dumps({'model': self.model, **self.options, **body}).encode()
        headers = {'Content-Type': 'application/json'}
        if self.api_key:
            headers['Authorization'] = f'Bearer {self.api_key}'
        return urllib.request.Request(self.url, data=data, headers=headers)

    def complete(self, body: dict, timeout_s: float) -> dict:
        """POST body (+ model and options) and return the first choice's message; raises on any failure."""
        req = self._request(body)
        try:
            with urllib.request.urlopen(req, timeout=timeout_s) as resp:
                out = json.loads(resp.read())
        except urllib.error.HTTPError as exc:   # the API's error message says what was wrong with the request
            raise RuntimeError(f'HTTP {exc.code}: {exc.read().decode(errors="replace")[:300]}') from None
        return out['choices'][0]['message']

    def stream(self, body: dict, timeout_s: float, on_text) -> dict:
        """Like complete(), with `stream: true`: calls on_text(piece) for every piece of content as it arrives and returns
        the assembled message (content and tool_calls, as complete() would). timeout_s bounds the whole response."""
        req = self._request({**body, 'stream': True})
        deadline = time.monotonic() + timeout_s
        content, calls = '', {}
        try:
            with urllib.request.urlopen(req, timeout=timeout_s) as resp:
                for raw in resp:
                    if time.monotonic() > deadline:
                        raise TimeoutError(f'no complete answer within {timeout_s} s')
                    line = raw.decode('utf-8', errors='replace').strip()
                    if not line.startswith('data:'):
                        continue
                    data = line[5:].strip()
                    if data == '[DONE]':
                        break
                    choices = json.loads(data).get('choices') or []
                    delta = choices[0].get('delta') or {} if choices else {}
                    if delta.get('content'):
                        content += delta['content']
                        on_text(delta['content'])
                    for tc in delta.get('tool_calls') or []:
                        call = calls.setdefault(tc.get('index', 0), {'id': '', 'type': 'function',
                                                                     'function': {'name': '', 'arguments': ''}})
                        call['id'] = tc.get('id') or call['id']
                        fn = tc.get('function') or {}
                        call['function']['name'] += fn.get('name') or ''
                        call['function']['arguments'] += fn.get('arguments') or ''
        except urllib.error.HTTPError as exc:
            raise RuntimeError(f'HTTP {exc.code}: {exc.read().decode(errors="replace")[:300]}') from None
        message = {'role': 'assistant', 'content': content or None}
        if calls:
            message['tool_calls'] = [calls[i] for i in sorted(calls)]
        return message
