"""Loopback-only map transport, independent of OS and environment proxies."""
import json
import urllib.request

_opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))

def post(endpoint, data):
    if endpoint not in {'scene', 'telemetry', 'frame'}:
        raise ValueError('Unsupported local map endpoint')
    req = urllib.request.Request(
        'http://127.0.0.1:8765/api/' + endpoint,
        json.dumps(data, allow_nan=False).encode(),
        {'Content-Type': 'application/json'},
    )
    with _opener.open(req, timeout=10) as response:
        return json.load(response)
