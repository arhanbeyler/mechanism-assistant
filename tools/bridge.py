"""Client of the add-in's development bridge: execute(code) runs Python inside Fusion and returns what it printed.
The bridge listens only if .bridge_enabled exists in the repository root; a number in that file is its port."""

import json
import os
import urllib.request

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def _read(name):
    try:
        with open(os.path.join(ROOT, name), encoding="utf-8") as fh:
            return fh.read().strip()
    except OSError:
        return ""


def port():
    text = _read(".bridge_enabled")
    return int(text) if text.isdigit() else 8765


def execute(code, timeout=300):
    req = urllib.request.Request(f"http://127.0.0.1:{port()}/exec", data=code.encode(),
                                 headers={"X-Token": _read(".bridge_token")}, method="POST")
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        d = json.loads(resp.read())
    if d.get("error"):
        raise RuntimeError(d["error"])
    return (d.get("value") or "").strip()
