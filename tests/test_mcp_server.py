"""The engines as MCP tools: protocol over stdio, and what the assistant is told when a request cannot be taken."""

import json
import os
import subprocess
import sys

import pytest

import mcp_server as M


def test_protocol_over_stdio():
    msgs = [{"jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {"protocolVersion": "2025-03-26"}},
            {"jsonrpc": "2.0", "method": "notifications/initialized"},
            {"jsonrpc": "2.0", "id": 2, "method": "tools/list"},
            {"jsonrpc": "2.0", "id": 3, "method": "tools/call", "params": {
                "name": "design", "arguments": {"kind": "spur_gear", "values": {"gear_ratio": 3, "torque_Nm": 2}}}},
            {"jsonrpc": "2.0", "id": 4, "method": "nope"}]
    p = subprocess.run([sys.executable, M.__file__], input="\n".join(map(json.dumps, msgs)) + "\nnot json\n",
                       capture_output=True, text=True, encoding="utf-8", timeout=60, cwd=os.path.dirname(M.__file__))
    out = [json.loads(line) for line in p.stdout.splitlines()]
    assert [o["id"] for o in out] == [1, 2, 3, 4, None]                       # no reply to the notification
    assert out[0]["result"]["protocolVersion"] == "2025-03-26"
    assert {t["name"] for t in out[1]["result"]["tools"]} == {"list_modules", "describe_module", "design", "draw_in_fusion"}
    r = json.loads(out[2]["result"]["content"][0]["text"])
    assert r["status"] == "ok" and r["result"]["gear"]["ratio"] == 3 and any("PLA" in a for a in r["assumptions"])
    assert out[3]["error"]["code"] == -32601 and out[4]["error"]["code"] == -32700


def test_every_module_is_listed_and_described():
    listed = {k for g in M.list_modules().values() for k in g}
    assert listed == set(M.llm_extract.MODULE_EXTRACTORS)
    for k in listed:
        d = M.describe_module(k)
        assert d["fields"] and "Never invent" not in d["how_values_are_meant"]


@pytest.mark.parametrize("kind, values, says", [
    ("gripper", {}, "Unknown module"),
    ("spur_gear", {"max_width_mm": 60}, "cannot be taken into account"),
    ("spur_gear", {"gear_ratio": "3"}, "must be of type"),
    ("spur_gear", {"gear_ratio": True}, "must be of type"),
    ("spur_gear", {"material": "wood"}, "must be one of"),
])
def test_bad_requests_are_refused_with_the_reason(kind, values, says):
    with pytest.raises(M.Refused, match=says):
        M.call("design", {"kind": kind, "values": values})


def test_missing_value_is_asked_for_not_filled_in():
    r = json.loads(M.call("design", {"kind": "spur_gear", "values": {"gear_ratio": 3}})[0]["text"])
    assert r["status"] == "missing" and "torque" in r["message"]
