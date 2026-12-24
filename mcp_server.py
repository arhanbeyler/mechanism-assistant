"""
MCP server (Model Context Protocol, stdio): the engines as tools for any AI assistant that speaks MCP.

The assistant plans and asks; the numbers still come from the engines, with their checks and their list of assumptions.
Nothing here calls a cloud service or the local LLM.  Standard library only.

    claude mcp add mechanism-assistant -- python <repo>/mcp_server.py

Tools: list_modules, describe_module, design, draw_in_fusion (the last needs Fusion with the add-in and its bridge, see
the README).
"""

import base64
import json
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, ROOT)

import llm_extract  # noqa: E402
import pipeline  # noqa: E402
from tools import bridge  # noqa: E402

INSTRUCTIONS = (
    "Sizes and verifies machine elements and mechanisms with textbook methods. Use describe_module before design. Pass only "
    "values the user gave or agreed to: leave the others out, the tool then names what is missing or states the default it "
    "used. Never state a dimension that no tool returned. Relay the assumptions and any failed check. For several elements "
    "in one power path, design them one after the other and pass on torque and speed.")
KIND = {"type": "string", "description": "module key from list_modules, e.g. spur_gear"}
VALUES = {"type": "object", "description": "field: value, with the fields and units of describe_module"}
TOOLS = [
    {"name": "list_modules", "description": "The machine elements and mechanisms that can be designed, by group.",
     "inputSchema": {"type": "object", "properties": {}}},
    {"name": "describe_module", "description": "The input fields of one module: type, allowed values, unit, usual range.",
     "inputSchema": {"type": "object", "properties": {"kind": KIND}, "required": ["kind"]}},
    {"name": "design", "description": "Size and verify one element. Returns the status (ok / failed / missing), the "
                                      "dimensions, every check with its utilisation, and the assumptions made.",
     "inputSchema": {"type": "object", "properties": {"kind": KIND, "values": VALUES}, "required": ["kind", "values"]}},
    {"name": "draw_in_fusion", "description": "Design as above and draw the result in the open Fusion 360, replacing the "
                                              "previous drawing of this tool; returns a picture. Fusion is busy meanwhile.",
     "inputSchema": {"type": "object", "properties": {"kind": KIND, "values": VALUES}, "required": ["kind", "values"]}},
]
DRAW = '''
import json, pipeline
_, fourbar = reload_modules()
des = fourbar.build(json.loads({fusion!r}))
vp = app.activeViewport
cam = vp.camera
cam.viewOrientation = adsk.core.ViewOrientations.IsoTopRightViewOrientation
cam.isSmoothTransition = False
vp.camera = cam
vp.fit()
vp.saveAsImageFile({image!r}, 900, 600)
print("drawn")
'''


class Refused(Exception):
    """A request the assistant can correct; the text tells it how."""


def _fields(kind):
    if kind not in llm_extract.MODULE_EXTRACTORS:
        raise Refused(f"Unknown module {kind!r}. Known: {', '.join(llm_extract.MODULE_EXTRACTORS)}.")
    return llm_extract.MODULE_EXTRACTORS[kind][0]["properties"]


def list_modules():
    groups = {g: {k: pipeline.MODULES[k]["title"] for k in ks} for g, ks in pipeline.MODULE_GROUPS}
    groups["Linkages"] = {"fourbar": "Four-bar linkage (six-bar for large swings)", **groups["Linkages"],
                          "path_synthesis": "Linkage through given points"}
    return groups


def describe_module(kind):
    sliders = {p["key"]: p for p in pipeline.MODULES.get(kind, {}).get("params", [])}
    out = {}
    for key, prop in _fields(kind).items():
        types = prop["type"] if isinstance(prop["type"], list) else [prop["type"]]
        out[key] = {"type": next(t for t in types if t != "null")}
        if "enum" in prop:
            out[key]["allowed"] = [e for e in prop["enum"] if e is not None]
        p = sliders.get(key, {})
        out[key].update({a: p[b] for a, b in (("meaning", "label"), ("unit", "unit"), ("usual_min", "min"), ("usual_max", "max"))
                         if p.get(b) not in (None, "")})
    return {"kind": kind, "title": llm_extract.DESCRIPTION[kind], "fields": out,
            "how_values_are_meant": llm_extract.MODULE_EXTRACTORS[kind][1].replace(llm_extract.COMMON, "")}


def _check(kind, values):
    fields = _fields(kind)
    for key, v in values.items():
        if key not in fields:
            raise Refused(f"{kind} has no field {key!r}, so it cannot be taken into account. Fields: {', '.join(fields)}.")
        types = fields[key]["type"] if isinstance(fields[key]["type"], list) else [fields[key]["type"]]
        good = {"number": (int, float), "integer": int, "string": str, "boolean": bool, "array": list}
        if v is not None and (not any(isinstance(v, good[t]) for t in types if t != "null")
                              or (isinstance(v, bool) and "boolean" not in types)):
            raise Refused(f"{key} must be of type {' / '.join(t for t in types if t != 'null')}, got {v!r}.")
        if "enum" in fields[key] and v not in fields[key]["enum"]:
            raise Refused(f"{key} must be one of {[e for e in fields[key]['enum'] if e is not None]}, got {v!r}.")


def _design(kind, values):
    _check(kind, values)
    spec = dict(llm_extract.ALL_FIELDS, **values)
    if kind != "fourbar":
        spec["mechanism_type"] = kind
    elif not values.get("mechanism_type"):
        spec["mechanism_type"] = "rocker_rocker" if values.get("input_swing_deg") else "crank_rocker"
    return pipeline.design_from_spec(spec)


def _report(r):
    skip = ("spec", "fusion", "target", "checks", "notes", "message", "status", "mechanism_type", "mu_curve", "x_curve")
    return {"status": r["status"], "message": r["message"], "assumptions": r.get("notes") or [],
            "checks": r.get("checks") or [], "result": {k: v for k, v in r.items() if k not in skip}}


def _text(value):
    return {"type": "text", "text": json.dumps(value, ensure_ascii=False, default=str)}


def call(name, args):
    """MCP content blocks for a tool call; raises Refused for something the assistant can correct."""
    if name == "list_modules":
        return [_text(list_modules())]
    if name not in [t["name"] for t in TOOLS]:
        raise Refused(f"Unknown tool {name!r}.")
    kind = args.get("kind")
    if name == "describe_module":
        return [_text(describe_module(kind))]
    r = _design(kind, args.get("values") or {})
    if name == "design" or r["status"] != "ok":
        return [_text(_report(r))]
    image = os.path.join(tempfile.gettempdir(), "mechanism_assistant_mcp.png")
    try:
        bridge.execute(DRAW.format(fusion=json.dumps(r["fusion"]), image=image))
    except (OSError, RuntimeError) as e:
        raise Refused(f"The design is fine but Fusion did not draw it ({str(e)[-200:]}). Is Fusion open with the "
                      "MechanismAssistant add-in, and does .bridge_enabled exist in the repository root?")
    with open(image, "rb") as fh:
        return [_text(_report(r)), {"type": "image", "data": base64.b64encode(fh.read()).decode(), "mimeType": "image/png"}]


def handle(msg):
    """Reply to one JSON-RPC message (None for a notification)."""
    if "id" not in msg:
        return None
    method, params = msg.get("method"), msg.get("params") or {}
    reply = {"jsonrpc": "2.0", "id": msg["id"]}
    if method == "initialize":
        return dict(reply, result={"protocolVersion": params.get("protocolVersion", "2025-06-18"), "capabilities": {"tools": {}},
                                   "serverInfo": {"name": "mechanism-assistant", "version": "1.1.0"},
                                   "instructions": INSTRUCTIONS})
    if method == "ping":
        return dict(reply, result={})
    if method == "tools/list":
        return dict(reply, result={"tools": TOOLS})
    if method == "tools/call":
        try:
            return dict(reply, result={"content": call(params.get("name"), params.get("arguments") or {}), "isError": False})
        except Refused as e:
            return dict(reply, result={"content": [{"type": "text", "text": str(e)}], "isError": True})
    return dict(reply, error={"code": -32601, "message": f"Method not found: {method}"})


def main():
    sys.stdin.reconfigure(encoding="utf-8")
    sys.stdout.reconfigure(encoding="utf-8", newline="\n")
    out, sys.stdout = sys.stdout, sys.stderr              # a stray print must not break the protocol
    for line in sys.stdin:
        if not line.strip():
            continue
        try:
            reply = handle(json.loads(line))
        except json.JSONDecodeError as e:
            reply = {"jsonrpc": "2.0", "id": None, "error": {"code": -32700, "message": f"Parse error: {e}"}}
        except Exception as e:                            # one bad call must not end the session
            reply = {"jsonrpc": "2.0", "id": None, "error": {"code": -32603, "message": f"{type(e).__name__}: {e}"}}
        if reply:
            out.write(json.dumps(reply, ensure_ascii=False) + "\n")
            out.flush()


if __name__ == "__main__":
    main()
